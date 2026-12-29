"""Sidecar records. No imports from the controller, simulator or model runtime."""

from collections import Counter
from contextlib import contextmanager, ExitStack
from datetime import datetime, timezone
import hashlib
from importlib import metadata
import json
import os
from pathlib import Path
import platform
import sys
from uuid import uuid4
from policy_identity import BUILD, SCHEMA as POLICY_SCHEMA, LoadTrace, fingerprint

SCHEMA = "rm01-log-v3"
KEYS = (
    "scenario_id",
    "episode_id",
    "controller_id",
    "attempt_id",
    "control_tick",
    "frame_id",
    "episode_frame",
)
FLAGS = (
    "tracking",
    "compute_called",
    "predict_called",
    "output_valid",
    "reset_executed",
    "law_skipped",
    "low_speed_pp_fallback",
)
V2_FILES = (
    "schema.json",
    "features_v2.csv",
    "laws_v2.csv",
    "telemetry_v2.csv",
    "runtime_events.jsonl",
    "tick_audit_v1.jsonl",
)
DATA_FILES = ("run_v3.json", "events_v3.jsonl", "issues_v3.jsonl")


def utc():
    return datetime.now(timezone.utc).isoformat()


def digest(file):
    with file.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def publish(path, data):
    # Directories are created exclusively. A leftover part file is not a completion marker.
    temporary = path.with_suffix(path.suffix + ".part")
    with temporary.open("x", encoding="utf-8", newline="\n") as f:
        f.write(encode(data) + "\n")
    temporary.rename(path)


def installed(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


class Journal:
    def __init__(self, root, args, version, default_backend, mode, run_id):
        self.root = root
        self.run_id = run_id
        self.link = {"schema": SCHEMA, "run_id": self.run_id}
        self.meta = {
            **self.link,
            "started_utc": utc(),
            "release": BUILD,
            "process_id": os.getpid(),
            "instrumentation": BUILD,
            "policy_schema": POLICY_SCHEMA,
            "mode": mode,
            "python_executable": sys.executable,
            "python_version": platform.python_version(),
            "platform": sys.platform,
            "machine": platform.machine(),
            "dependencies": {
                name: installed(name)
                for name in ("numpy", "mujoco", "opencv-python", "opencv-python-headless")
            },
            "default_backend": default_backend,
            "version": version,
            "algorithm": args.algo,
            "controller_id": args.controller_id or args.algo,
            "default_attempt_id": args.attempt_id,
            "zero_control": args.zero_control,
            "handshake": args.handshake,
            "entry_sha256": digest(Path(__file__).with_name("active.py")),
            "event_key": ["run_id", "sequence"],
            "source_key": list(KEYS),
            "units": {"time": "s", "sent_wrench": ["N", "N", "N", "N m", "N m", "N m"]},
        }
        self.events = self.issues = 0
        self.backends = Counter()
        self.reasons = Counter()
        self.interrupted = False
        self.policy = None

    def issue(self, kind, exc, frame_id=None):
        record = {
            **self.link,
            "index": self.issues,
            "utc": utc(),
            "kind": kind,
            "next_sequence": self.events,
            "error_type": type(exc).__name__,
            "message": str(exc)[:512],
            "frame_id": frame_id if type(frame_id) is int else None,
        }
        self.errors.write(encode(record) + "\n")
        self.errors.flush()
        self.issues += 1

    def image(self, trace):
        self.backends[trace["backend_used"]] += 1
        if trace["backend_reason"] is not None:
            self.reasons[trace["backend_reason"]] += 1

    def tick(self, audit, imu_time_s, trace, cache_present, label_source):
        sent = audit["sent_wrench"]
        row = {
            **self.link,
            "sequence": self.events,
            **{k: audit[k] for k in KEYS + FLAGS},
            "image_time_s": audit["image_time_s"],
            "imu_time_s": imu_time_s,
            "status": audit["status"],
            "action_source": audit["action_source"],
            "episode_start": audit["control_tick"] == 0,
            "episode_start_reason": audit["episode_start_reason"],
            "reset_reason": audit["reset_reason"],
            "cache_present": cache_present,
            "entry_track_s": audit["entry"]["last_track_sim_time_s"],
            "after_track_s": audit["after"]["last_track_sim_time_s"],
            "label_valid": bool(label_source) if self.meta["mode"] == "v2" else None,
            "label_source": label_source or None,
            "nonzero_sent": any(sent),
            "sent_wrench": sent,
            **trace,
        }
        self.stream.write(encode(row) + "\n")
        self.stream.flush()
        self.events += 1

    def finish(self, status):
        files = V2_FILES if self.meta["mode"] == "v2" else ("config.json", "telemetry.csv")
        hashes = {
            name: digest(self.root / name)
            for name in DATA_FILES + files
            if (self.root / name).is_file()
        }
        if status == "complete" and len(hashes) != len(DATA_FILES + files):
            raise RuntimeError("required log file missing at close")
        receipt = self.policy.receipt() if self.policy is not None else None
        publish(
            self.root / "finish_v3.json",
            {
                **self.link,
                "ended_utc": utc(),
                "status": status,
                "policy_identity": receipt,
                "policy_identity_sha256": fingerprint(receipt),
                "events": self.events,
                "issues": self.issues,
                "image_backends": dict(self.backends),
                "image_reasons": dict(self.reasons),
                "sha256": hashes,
            },
        )


@contextmanager
def _capture(journal):
    root = journal.root
    publish(root / "run_v3.json", journal.meta)
    status = "failed"
    try:
        with (
            (root / "events_v3.jsonl").open("x", encoding="utf-8", newline="\n") as stream,
            (root / "issues_v3.jsonl").open("x", encoding="utf-8", newline="\n") as errors,
        ):
            journal.stream, journal.errors = stream, errors
            try:
                yield journal
            except BaseException as exc:
                try:
                    journal.issue("fatal", exc)
                except Exception as logging_error:
                    exc.add_note(f"writing fatal log failed: {logging_error}")
                raise
            else:
                status = "interrupted" if journal.interrupted else "complete"
    except BaseException as exc:
        # Keep the original exception if the disk also failed during finalization.
        try:
            journal.finish("failed")
        except Exception as closing:
            exc.add_note(f"finalizing log failed: {closing}")
        raise
    journal.finish(status)


class Recorders:
    def __init__(self, journals):
        self.journals = journals
        self.link = journals[0].link
        self.policy = None

    def bind_policy(self, algorithm, cfg):
        self.policy = LoadTrace(self.link["run_id"], algorithm, cfg)
        for item in self.journals:
            item.policy = self.policy
        return self.policy

    def issue(self, *args):
        for item in self.journals:
            item.issue(*args)

    def image(self, trace):
        for item in self.journals:
            item.image(trace)

    def tick(self, audit, imu_time_s, trace, cache_present, label_source):
        if self.policy is not None:
            self.policy.observe(audit)
        for item in self.journals:
            label = label_source if item.meta["mode"] == "v2" else None
            item.tick(audit, imu_time_s, trace, cache_present, label)

    def interrupt(self):
        for item in self.journals:
            item.interrupted = True


@contextmanager
def recording(telemetry_dir, args, version, default_backend):
    if telemetry_dir is None and not args.record_v2:
        yield None
        return
    run_id = uuid4().hex
    with ExitStack() as stack:
        journals = []
        for root, mode in ((args.record_v2, "v2"), (telemetry_dir, "telemetry")):
            if root:
                item = Journal(Path(root), args, version, default_backend, mode, run_id)
                journals.append(stack.enter_context(_capture(item)))
        yield Recorders(journals)
