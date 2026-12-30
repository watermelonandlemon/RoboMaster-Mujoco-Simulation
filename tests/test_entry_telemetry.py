# -*- coding: utf-8 -*-
"""入口级测试：驱动 active.main() 走完日志初始化与遥测写入。

不依赖 MuJoCo：用测试替身替换 SensorSubscriber / ForcePublisher，事件由脚本喂入。
日志写入临时目录（改写模块级 __file__），不污染发布包。
"""
import csv, hashlib, io, json, sys, time
from tempfile import TemporaryDirectory
from contextlib import contextmanager, redirect_stdout
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import active


@contextmanager
def _tempdir():
    with TemporaryDirectory() as name:
        yield Path(name)


class _ScriptedSubscriber:
    """按脚本返回事件；脚本耗尽后抛 KeyboardInterrupt，让入口按 Ctrl-C 正常收尾。"""

    script = []

    def __init__(self, *args, **kwargs):
        self.events = list(type(self).script)

    def recv(self, timeout=0.05):
        if not self.events:
            raise KeyboardInterrupt
        return self.events.pop(0)

    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class _Publisher:
    def __init__(self, *args, **kwargs):
        self.sent = []

    def bind_observation(self, event):
        self.bound = event["frame_id"]

    def send(self, force, frame_id=None):
        if frame_id is not None:
            assert self.bound == frame_id
            type(self).numbered.append(frame_id)
        self.sent.append((tuple(float(x) for x in force), frame_id))

    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class _FrozenClock:
    """只冻结 strftime（用于制造同秒目录名），其余时钟透传真值。"""

    def __init__(self, stamp):
        self.stamp = stamp

    def strftime(self, fmt):
        return self.stamp

    @staticmethod
    def monotonic():
        return time.monotonic()

    @staticmethod
    def sleep(seconds):
        return time.sleep(seconds)


def _green_image(with_target):
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    if with_target:
        image[116:124, 157:163] = [0, 255, 0]
    return image.tobytes()


def _identity(t):
    return dict(
        sensor_session="f" * 32,
        sensor_generation=1,
        episode_seq=1,
        episode_frame=3 if t == 0.5 else 0,
    )


def _imu_event(t):
    return {
        "topic": "dart/imu",
        "version": 2,
        "frame_id": 3 if t == 0.5 else int(t != 0),
        "time_s": t,
        "data": {
            **_identity(t),
            "angular_velocity_body_rad_s": [0.0, 0.0, 0.0],
            "acceleration_body_mps2": [0.0, 0.0, 0.0],
            "acceleration_valid": False,
        },
    }


def _image_event(t, with_target):
    return {
        "topic": "dart/image",
        "version": 2,
        **_identity(t),
        "frame_id": 3 if t == 0.5 else 1,
        "time_s": t,
        "width": 320,
        "height": 240,
        "image_rgb": _green_image(with_target),
    }


def _vision_event(t, u=160.0, v=120.0, visible=True):
    return {
        "topic": "dart/vision_gt",
        "frame_id": 1,
        "time_s": t,
        "data": {
            "valid": True,
            "width": 320,
            "height": 240,
            "fovy_deg": 70.0,
            "image_available": True,
            "targets": {"base": {"u": u, "v": v, "visible": visible}},
        },
    }


def _run(root, script, stamp=None, argv=None):
    """在 root 下跑一次 main()，返回结果字典与 stdout。"""
    saved = {
        "file": active.__file__,
        "sub": active.SensorSubscriber,
        "pub": active.ForcePublisher,
        "clock": active.time,
        "argv": sys.argv,
    }
    _Publisher.numbered = []
    _ScriptedSubscriber.script = list(script)
    active.__file__ = str(Path(root) / "active.py")
    active.SensorSubscriber = _ScriptedSubscriber
    active.ForcePublisher = _Publisher
    if stamp is not None:
        active.time = _FrozenClock(stamp)
    sys.argv = list(argv or ["active.py"])
    buffer = io.StringIO()
    result = {"system_exit": None, "exception": None}
    try:
        with redirect_stdout(buffer):
            active.main()
    except SystemExit as exc:
        result["system_exit"] = exc.code
    except BaseException as exc:  # noqa: BLE001 - 需要暴露真实异常类型
        result["exception"] = f"{type(exc).__name__}: {exc}"
    finally:
        active.__file__ = saved["file"]
        active.SensorSubscriber = saved["sub"]
        active.ForcePublisher = saved["pub"]
        active.time = saved["clock"]
        sys.argv = saved["argv"]
    result["numbered"] = list(_Publisher.numbered)
    result["stdout"] = buffer.getvalue()
    return result


def _log_dirs(root):
    logs = Path(root) / "logs"
    return sorted(p for p in logs.iterdir() if p.is_dir()) if logs.exists() else []


def _read_telemetry(root):
    dirs = _log_dirs(root)
    assert len(dirs) == 1, f"期望 1 个日志目录，实际 {dirs}"
    with open(dirs[0] / "telemetry.csv", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        return list(reader), tuple(reader.fieldnames or ())


def _hashes(root):
    return {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(Path(root).rglob("*"))
        if path.is_file()
    }


def test_tracking_frame_writes_one_row():
    with _tempdir() as root:
        result = _run(root, [_imu_event(0.0), _imu_event(0.5), _image_event(0.5, True)])
        assert result["exception"] is None, result["exception"]
        assert result["system_exit"] is None, result["system_exit"]
        rows, fields = _read_telemetry(root)
        assert fields == active.TELEMETRY_COLUMNS, fields
        assert len(rows) == 1, f"期望 1 行遥测，实际 {len(rows)}"
        row = rows[0]
        assert row["status"] == "tracking", row["status"]
        assert abs(float(row["pixel_u"]) - 159.5) < 1.0
        assert abs(float(row["pixel_v"]) - 119.5) < 1.0
        # diag 里的六列必须真的落盘，而不是写成空
        for key in active.DIAG_COLUMNS:
            assert row[key] not in ("", None), f"{key} 未写入"
            float(row[key])
        for key in ("fx_N", "fy_N", "fz_N"):
            float(row[key])

    # 回归：frame_id 恰好可被 30 整除、但图像与 IMU 不同步时，入口仍应安全
    # 拒收未配对帧。不得记入遥测或发出带帧号的应答。
    with _tempdir() as root:
        image = _image_event(0.0, True)
        image["frame_id"] = 30
        result = _run(root, [_imu_event(0.0), _imu_event(0.5), image])
        assert result["exception"] is None, result["exception"]
        assert "unmatched_image frame_id=30" in result["stdout"]
        assert not _read_telemetry(root)[0]
        assert not result["numbered"]


def test_missing_target_writes_degraded_row():
    with _tempdir() as root:
        result = _run(root, [_imu_event(0.0), _imu_event(0.5), _image_event(0.5, False)])
        assert result["exception"] is None, result["exception"]
        rows, fields = _read_telemetry(root)
        assert fields == active.TELEMETRY_COLUMNS
        assert len(rows) == 1
        row = rows[0]
        assert row["status"] == "target_not_detected", row["status"]
        assert row["visible"] == "False"
        assert row["fx_N"] == "" and row["range_est_m"] == ""


def test_second_start_in_same_second_is_refused():
    stamp = "20260101_000000"
    with _tempdir() as root:
        first = _run(root, [_imu_event(0.0), _imu_event(0.5), _image_event(0.5, True)], stamp=stamp)
        assert first["exception"] is None, first["exception"]
        before = _hashes(root)
        second = _run(root, [_imu_event(0.0)], stamp=stamp)
        assert second["system_exit"] == 2, second
        assert "日志目录已存在" in second["stdout"], second["stdout"]
        assert _hashes(root) == before, "第二次启动改动了第一次的记录"
        assert len(_log_dirs(root)) == 1, _log_dirs(root)


def test_config_records_version_algorithm_and_backend():
    with _tempdir() as root:
        result = _run(root, [_imu_event(0.0)])
        assert result["exception"] is None, result["exception"]
        dirs = _log_dirs(root)
        assert len(dirs) == 1
        config = json.loads((dirs[0] / "config.json").read_text(encoding="utf-8"))
        assert config["version"] == active.VERSION
        assert config["algorithm"] == active.DEFAULT_ALGORITHM
        assert config["algorithm_name"] == active.ALGORITHMS[config["algorithm"]]
        assert config["input_topics"] == ["dart/image", "dart/imu"]
        assert config["forbidden_topics"] == ["dart/state", "dart/vision_gt"]
        assert config["detection_backend"] in ("opencv", "numpy")


def test_online_visual_input_is_always_the_camera_image():
    with _tempdir() as root:
        result = _run(root, [_imu_event(0.0)])
        assert result["exception"] is None, result["exception"]
        dirs = _log_dirs(root)
        config = json.loads((dirs[0] / "config.json").read_text(encoding="utf-8"))
        assert config["input_topics"] == ["dart/image", "dart/imu"]
        assert config["forbidden_topics"] == ["dart/state", "dart/vision_gt"]


def test_config_records_launch_prior_without_target_position():
    with _tempdir() as root:
        result = _run(root, [_imu_event(0.0)])
        assert result["exception"] is None, result["exception"]
        config = json.loads((_log_dirs(root)[0] / "config.json").read_text(encoding="utf-8"))
        prior = config["initial_condition_prior"]
        assert prior["use_launch_position"] is True
        assert "target_base_world_m" not in prior


def test_collector_shutdown_marker_waits_for_final_frame_and_closes_v2():
    with _tempdir() as root:
        v2_dir = root / "v2"
        shutdown = root / "collector_shutdown.json"
        shutdown.write_text(
            json.dumps({"simulator_return_code": 0, "final_frame_id": 1}), encoding="utf-8"
        )
        result = _run(
            root,
            [_imu_event(0.1), _image_event(0.1, False)],
            argv=[
                "active.py",
                "--no-csv",
                "--handshake",
                "--record-v2",
                str(v2_dir),
                "--shutdown-file",
                str(shutdown),
            ],
        )
        assert result["exception"] is None, result
        assert result["system_exit"] is None, result
        assert "orderly stop after final frame 1" in result["stdout"]
        events = [
            json.loads(line)
            for line in (v2_dir / "runtime_events.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        assert len(events) == 1
        assert events[0]["frame_id"] == 1
        assert events[0]["reset_reason"] == "target_loss_reset_sim_time"


def test_record_laws_alone_includes_tracking_rows(tmp_path):
    path = tmp_path / "laws.csv"
    result = _run(
        tmp_path,
        [_imu_event(0.0), _imu_event(0.5), _image_event(0.5, True)],
        argv=["active.py", "--record-laws", str(path)],
    )
    assert result["exception"] is None, result
    with path.open(encoding="utf-8", newline="") as handle:
        header, *rows = csv.reader(handle)
    assert len(rows) == 1
    assert header == [f"l{i}_{axis}" for i in range(7) for axis in "xyz"] + ["time_s", "tag"]
    assert len(rows[0]) == len(header)
    assert np.isfinite(np.asarray(rows[0][:-2], dtype=float)).all()


@pytest.mark.parametrize(
    "options",
    [
        ["--version", "v4.8"],
        ["--algo", "ensemble"],
        ["--algo", "pure_pursuit"],
        ["--mode", "model", "--zero-control"],
        ["--mode", "model", "--set", "neuro_expert_blend=0.2"],
        ["--set", "neuro_policy_file=missing.npz"],
    ],
)
def test_invalid_options_rejected_before_writing_files(tmp_path, options):
    result = _run(tmp_path, [], argv=["active.py", *options])
    assert result["system_exit"] == 2
    assert not (tmp_path / "logs").exists()


@pytest.mark.parametrize("name,mode", [("mlp_512", "hybrid"), ("tcn_s", "model"), ("knn", "model")])
def test_selected_policy_in_config_and_schema(tmp_path, name, mode):
    v2 = tmp_path / "v2"
    result = _run(
        tmp_path,
        [_imu_event(0.0), _imu_event(0.5), _image_event(0.5, True)],
        argv=["active.py", "--mode", mode, "--model", name, "--record-v2", str(v2)],
    )
    assert result["exception"] is None and result["system_exit"] is None, result
    (folder,) = _log_dirs(tmp_path)
    files = [folder / "config.json", v2 / "schema.json"]
    configs = [json.loads(f.read_text(encoding="utf-8")) for f in files]
    for config in configs:
        assert config["version"] == "4.9"
        assert config["algorithm"] == "neuro"
        cfg = config["effective_controller_config"]
        assert cfg["neuro_policy_file"] == f"neuro_policy_{name}.npz"
        assert cfg["neuro_require_policy"] == (mode == "model")
    assert configs[0]["effective_controller_config"] == configs[1]["effective_controller_config"]
