"""演示的命中判定取自仿真端，控制分支取自逐拍记录。"""
import json
import subprocess
import sys
from pathlib import Path

import pytest

import demo


def write_result(directory, hit="True", contact="1.25", frames=2):
    (directory / "truth").mkdir()
    (directory / "summary.csv").write_text(
        "target_mode,hit,contact_time_s,sim_time_s,image_frames\n"
        f"random_moving,{hit},{contact},1.25,{frames}\n",
        encoding="utf-8-sig",
    )
    (directory / "truth" / "episode_001.csv").write_text(
        "frame_id\n0\n1\n", encoding="utf-8-sig"
    )


def test_hit_uses_reported_time(tmp_path):
    write_result(tmp_path)
    assert demo.load_result(tmp_path) == (1, "命中 HIT    首次接触 1.2500 s")


def test_miss(tmp_path):
    write_result(tmp_path, hit="False", contact="")
    assert demo.load_result(tmp_path) == (1, "未命中 MISS")


@pytest.mark.parametrize("values", [
    {"hit": ""}, {"frames": 3}, {"contact": "NaN"}, {"contact": "1.5"},
])
def test_bad_result_is_rejected(tmp_path, values):
    write_result(tmp_path, **values)
    with pytest.raises(ValueError):
        demo.load_result(tmp_path)


def test_missing_simulator(tmp_path):
    result = subprocess.run(
        [sys.executable, "-X", "utf8", str(Path(demo.__file__)), str(tmp_path)],
        capture_output=True, encoding="utf-8", timeout=15,
    )
    assert result.returncode == 2
    assert "model.xml" in result.stderr


def write_audit(directory, rows):
    path = directory / "tick_audit_v1.jsonl"
    path.write_text("".join(json.dumps({
        "frame_id": frame, "algorithm": "mpc",
        "action_source": source, "low_speed_pp_fallback": fallback,
    }) + "\n" for frame, source, fallback in rows), encoding="utf-8")


def test_demo_separates_fallback_from_base_law(tmp_path):
    write_audit(tmp_path, [(0, "zero_command", False), (3, "law_skipped", False),
                           (6, "law_executed", False), (9, "law_executed", True)])
    assert demo.read_activity(tmp_path, 11) == (4, 2, 1)


@pytest.mark.parametrize("row", [
    (3, "law_executed", False), (0, "law_executed", "False"), (0, "law_skipped", True),
])
def test_invalid_audit_is_rejected(tmp_path, row):
    write_audit(tmp_path, [row])
    with pytest.raises(ValueError):
        demo.read_activity(tmp_path, 0)


def test_demo_verifies_controller(tmp_path):
    path = tmp_path / "schema.json"
    path.write_text(json.dumps({"version": "4.6", "algorithm": "mpc"}), encoding="utf-8")
    assert demo.verify_controller(tmp_path) is None


@pytest.mark.parametrize("version, algorithm", [
    ("4.5", "mpc"), ("4.6", "zem"), ("4.5", "zem"),
])
def test_demo_rejects_other_controller(tmp_path, version, algorithm):
    path = tmp_path / "schema.json"
    path.write_text(json.dumps({"version": version, "algorithm": algorithm}), encoding="utf-8")
    with pytest.raises(ValueError, match=r"v4\.6"):
        demo.verify_controller(tmp_path)


@pytest.mark.parametrize("options, expected", [([], "0"), (["--seed", "20261215"], "20261215")])
def test_demo_forwards_target_seed(tmp_path, monkeypatch, options, expected):
    for name in ("main.py", "headless.py", "model.xml"):
        (tmp_path / name).touch()
    monkeypatch.setattr(demo, "ROOT", tmp_path)
    monkeypatch.setattr(sys, "argv", [
        "demo.py", str(tmp_path), "--sim-python", sys.executable, *options,
    ])

    class ServerLaunch(Exception):
        pass

    def inspect_command(args, **kwargs):
        assert args.count("--seed") == 1
        assert args[args.index("--seed") + 1] == expected
        assert args[args.index("--target-mode") + 1] == "random_moving"
        assert args[args.index("--controller-algorithm") + 1] == "mpc"
        raise ServerLaunch

    monkeypatch.setattr(demo.subprocess, "Popen", inspect_command)
    with pytest.raises(ServerLaunch):
        demo.main()
