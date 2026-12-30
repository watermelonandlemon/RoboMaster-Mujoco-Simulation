"""演示的命中判定取自仿真端，控制分支取自逐拍记录。"""

import json
import subprocess
import sys
from pathlib import Path

import pytest

import demo
from neuro_policies import load
from policy_identity import BUILD, SCHEMA, LoadTrace, fingerprint


def write_result(directory, hit="True", contact="1.25", frames=2):
    (directory / "truth").mkdir()
    (directory / "summary.csv").write_text(
        "target_mode,hit,contact_time_s,sim_time_s,image_frames\n"
        f"random_moving,{hit},{contact},1.25,{frames}\n",
        encoding="utf-8-sig",
    )
    (directory / "truth" / "episode_001.csv").write_text("frame_id\n0\n1\n", encoding="utf-8-sig")


def test_hit_uses_reported_time(tmp_path):
    write_result(tmp_path)
    assert demo.load_result(tmp_path) == (1, "命中 HIT    首次接触 1.2500 s")


def test_miss(tmp_path):
    write_result(tmp_path, hit="False", contact="")
    assert demo.load_result(tmp_path) == (1, "未命中 MISS")


@pytest.mark.parametrize(
    "values",
    [
        {"hit": ""},
        {"frames": 3},
        {"contact": "NaN"},
        {"contact": "1.5"},
    ],
)
def test_bad_result_is_rejected(tmp_path, values):
    write_result(tmp_path, **values)
    with pytest.raises(ValueError):
        demo.load_result(tmp_path)


def test_missing_simulator(tmp_path):
    result = subprocess.run(
        [sys.executable, "-X", "utf8", str(Path(demo.__file__)), str(tmp_path)],
        capture_output=True,
        encoding="utf-8",
        timeout=15,
    )
    assert result.returncode == 2
    assert "model.xml" in result.stderr


def write_run(folder, predict):
    """模拟单个控制拍，模型从随包文件读取。"""
    name = demo.MODEL_FILES[demo.DEFAULT_MODEL]
    cfg = {**demo.DEFAULTS, "neuro_policy_file": name}
    if predict:
        cfg.update(demo.MODEL_ONLY)
    run = {
        "policy_schema": SCHEMA,
        "instrumentation": BUILD,
        "release": BUILD,
        "zero_control": False,
        "run_id": "test",
    }
    trace = LoadTrace("test", "neuro", cfg)
    kind = None
    if predict:
        kind, _ = trace.load(demo.MODEL_DIR / name, load)
    row = {
        "frame_id": 0,
        "algorithm": "neuro",
        "policy_kind": kind,
        "action_source": "pure_network" if predict else "expert_moving_latched",
        "predict_called": predict,
        "output_valid": predict,
        "forward_entered": predict,
    }
    trace.observe(row)
    receipt = trace.receipt()
    finish = {
        "status": "complete",
        "issues": 0,
        "policy_identity": receipt,
        "policy_identity_sha256": fingerprint(receipt),
    }
    schema = {"algorithm": "neuro", "version": "4.9", "effective_controller_config": cfg}
    for key, obj in (
        ("run_v3.json", run),
        ("finish_v3.json", finish),
        ("schema.json", schema),
        ("tick_audit_v1.jsonl", row),
        ("events_v3.jsonl", row),
    ):
        (folder / key).write_text(json.dumps(obj), encoding="utf-8")


@pytest.mark.parametrize("predict", [False, True])
def test_default_mode_can_finish_without_loading_weights(tmp_path, predict):
    write_run(tmp_path, predict)
    receipt, branches = demo.read_activity(
        tmp_path, 0, demo.DEFAULT_MODEL, "model" if predict else "hybrid"
    )
    assert receipt["predict_calls"] == int(predict)
    assert receipt["status"] == ("loaded" if predict else "not_loaded")
    assert dict(branches) == {("pure_network" if predict else "expert_moving_latched"): 1}


@pytest.mark.parametrize(
    "field, value",
    [
        ("frame_id", 3),
        ("algorithm", "ensemble"),
        ("predict_called", 1),
        ("predict_called", False),
        ("output_valid", False),
        ("policy_kind", "knn"),
    ],
)
def test_inconsistent_audit_is_rejected(tmp_path, field, value):
    write_run(tmp_path, True)
    audit = tmp_path / "tick_audit_v1.jsonl"
    row = json.loads(audit.read_text(encoding="utf-8"))
    row[field] = value
    audit.write_text(json.dumps(row), encoding="utf-8")
    with pytest.raises(ValueError):
        demo.read_activity(tmp_path, 0, demo.DEFAULT_MODEL, "model")


def test_mismatched_model_hash_is_rejected(tmp_path):
    write_run(tmp_path, True)
    path = tmp_path / "finish_v3.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    data["policy_identity"]["load"]["sha256"] = "0" * 64
    data["policy_identity_sha256"] = fingerprint(data["policy_identity"])
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="模型文件"):
        demo.read_activity(tmp_path, 0, demo.DEFAULT_MODEL, "model")


@pytest.mark.parametrize("model, mode", [("mlp_64", "model"), ("mlp_512", "hybrid")])
def test_wrong_model_or_mode_is_rejected(tmp_path, model, mode):
    write_run(tmp_path, True)
    with pytest.raises(ValueError):
        demo.read_activity(tmp_path, 0, model, mode)


@pytest.mark.parametrize("option", ["--mode", "--model"])
def test_invalid_option_does_not_start_demo(tmp_path, monkeypatch, option):
    monkeypatch.setattr(demo, "ROOT", tmp_path)
    monkeypatch.setattr(sys, "argv", ["demo.py", str(tmp_path), option, "invalid"])
    with pytest.raises(SystemExit) as error:
        demo.main()
    assert error.value.code == 2
    assert not (tmp_path / "runs").exists()


@pytest.mark.parametrize("options, expected", [([], "20261215"), (["--seed", "0"], "0")])
def test_demo_forwards_target_seed(tmp_path, monkeypatch, options, expected):
    for name in ("main.py", "headless.py", "model.xml"):
        (tmp_path / name).touch()
    monkeypatch.setattr(demo, "ROOT", tmp_path)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "demo.py",
            str(tmp_path),
            "--sim-python",
            sys.executable,
            *options,
        ],
    )

    class ServerLaunch(Exception):
        pass

    def inspect_command(args, **kwargs):
        assert args.count("--seed") == 1
        assert args[args.index("--seed") + 1] == expected
        assert args[args.index("--target-mode") + 1] == "random_moving"
        assert args[args.index("--controller-algorithm") + 1] == "neuro"
        raise ServerLaunch

    monkeypatch.setattr(demo.subprocess, "Popen", inspect_command)
    with pytest.raises(ServerLaunch):
        demo.main()
