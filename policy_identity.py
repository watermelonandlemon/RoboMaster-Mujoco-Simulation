"""Model provenance for one recorder session. No model imports or data-dependent path reads on verification."""

from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import re

SCHEMA = "rm01-policy-identity-v1"
BUILD = "RM01-v4.9"
STATES = {"loaded", "missing", "read_error", "decode_error"}


def fingerprint(value):
    text = json.dumps(
        value, sort_keys=True, allow_nan=False, ensure_ascii=False, separators=(",", ":")
    )
    return sha256(text.encode("utf-8")).hexdigest()


def configured(config):
    if config is None:
        return "zero_control", None
    if config["algorithm"] != "neuro":
        return "not_applicable", None
    cfg = config["effective_controller_config"]
    return "not_loaded", str(cfg.get("neuro_policy_file", "neuro_policy.npz"))


class LoadTrace:
    """One lazy policy cache per controller lifetime, including all episode resets."""

    def __init__(self, run_id, algorithm, cfg):
        config = (
            None if cfg is None else {"algorithm": algorithm, "effective_controller_config": cfg}
        )
        self.state, self.requested = configured(config)
        self.run_id = run_id
        self.config_sha256 = fingerprint(cfg)
        self.attempt = None
        self.events = self.calls = self.valid = 0
        self.first = self.last = None

    def load(self, path, decoder):
        # The bytes used for SHA-256 are also the sole input to the existing decoder.
        # No file-stat guess, reopen, model prefetch or per-tick file reads.
        if self.attempt is not None or self.state != "not_loaded":
            raise RuntimeError("policy cache unexpectedly reopened within a run")
        record = {
            "path": str(path.absolute()),
            "sequence": self.events,
            "bytes": None,
            "sha256": None,
            "kind": None,
            "error_type": None,
        }
        self.attempt = record
        try:
            blob = path.read_bytes()
        except (OSError, ValueError) as exc:
            self.state = "missing" if isinstance(exc, FileNotFoundError) else "read_error"
            record["error_type"] = type(exc).__name__
            raise
        record.update(bytes=len(blob), sha256=sha256(blob).hexdigest())
        try:
            kind, params = decoder(BytesIO(blob))
        except Exception as exc:
            self.state = "decode_error"
            record["error_type"] = type(exc).__name__
            raise
        self.state = "loaded"
        record["kind"] = str(kind)
        return kind, params

    def observe(self, audit):
        if audit["predict_called"]:
            if self.first is None:
                self.first = self.events
            self.last = self.events
            self.calls += 1
        self.valid += int(audit["output_valid"])
        self.events += 1

    def receipt(self):
        return {
            "schema": SCHEMA,
            "run_id": self.run_id,
            "config_sha256": self.config_sha256,
            "requested": self.requested,
            "status": self.state,
            "load": self.attempt,
            "completed_ticks": self.events,
            "predict_calls": self.calls,
            "valid_outputs": self.valid,
            "first_predict_sequence": self.first,
            "last_predict_sequence": self.last,
        }


def _require(value, reason):
    if not value:
        raise ValueError("policy_identity." + reason)


def _same(got, wanted, field):
    _require(type(got) is type(wanted) and got == wanted, field)


def verify_identity(meta, finish, config, events, audit=None):
    """Cross-check the model receipt and tick log produced by this release."""
    _same(meta.get("policy_schema"), SCHEMA, "schema")
    _same(meta.get("release"), BUILD, "release")
    _same(meta.get("instrumentation"), BUILD, "instrumentation")
    record = finish.get("policy_identity")
    _require(type(record) is dict, "missing")
    _same(finish.get("policy_identity_sha256"), fingerprint(record), "receipt_sha256")
    _same(record.get("schema"), SCHEMA, "schema")
    _same(record["run_id"], meta["run_id"], "run_id")
    cfg = config["effective_controller_config"]
    _same(cfg is None, meta["zero_control"], "zero_control")
    _same(record["config_sha256"], fingerprint(cfg), "config_sha256")
    state, requested = configured(None if cfg is None else config)
    _same(record["requested"], requested, "requested")
    _same(record["completed_ticks"], len(events), "completed_ticks")
    calls = [i for i, e in enumerate(events) if e["predict_called"]]
    _same(record["predict_calls"], len(calls), "predict_calls")
    _same(record["valid_outputs"], sum(int(e["output_valid"]) for e in events), "valid_outputs")
    _same(record["first_predict_sequence"], calls[0] if calls else None, "first_predict_sequence")
    _same(record["last_predict_sequence"], calls[-1] if calls else None, "last_predict_sequence")
    attempt = record["load"]
    status = record["status"]
    if attempt is None:
        _same(status, state, "status")
    else:
        _require(type(attempt) is dict and state == "not_loaded" and status in STATES, "attempt")
        p = Path(attempt["path"])
        selector = Path(requested)
        _require(
            p.is_absolute() and (p == selector if selector.is_absolute() else p.name == requested),
            "path",
        )
        sequence = attempt["sequence"]
        _require(type(sequence) is int and 0 <= sequence <= len(events), "sequence")
        if calls:
            _require(sequence <= calls[0], "sequence after predict")
        if status in ("loaded", "decode_error"):
            _require(
                type(attempt["bytes"]) is int and attempt["bytes"] >= int(status == "loaded"),
                "bytes",
            )
            _require(re.fullmatch("[0-9a-f]{64}", attempt["sha256"] or ""), "sha256")
        else:
            _require(attempt["bytes"] is None and attempt["sha256"] is None, "digest without read")
        if status == "loaded":
            _require(
                isinstance(attempt["kind"], str)
                and attempt["kind"]
                and attempt["error_type"] is None,
                "kind",
            )
        else:
            _require(
                attempt["kind"] is None
                and isinstance(attempt["error_type"], str)
                and attempt["error_type"],
                "error_type",
            )
            _same(attempt["error_type"] == "FileNotFoundError", status == "missing", "missing")
    _require(not calls or status == "loaded", "called without load")
    if audit is not None:
        _same(len(audit), len(events), "audit length")
        for i in calls:
            _same(audit[i]["policy_kind"], attempt["kind"], "policy_kind")
        entered = [i for i, row in enumerate(audit) if row["forward_entered"]]
        if entered:
            _require(
                attempt is not None and attempt["sequence"] <= entered[0], "forward without load"
            )
    return record
