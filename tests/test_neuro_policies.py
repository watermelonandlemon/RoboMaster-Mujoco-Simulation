# -*- coding: utf-8 -*-
"""v4.9 策略族纯 NumPy 前向测试。"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import active  # noqa: E402
from guidance import VisualGuidanceController  # noqa: E402
from neuro_policies import load, predict  # noqa: E402


def test_tcn_forward_and_history():
    params = {
        "tcn_layers": np.asarray(1),
        "tcn_length": np.asarray(4),
        "tcn_w0": np.ones((3, 24, 3)) * 0.01,
        "tcn_b0": np.zeros(3),
        "tcn_dilation0": np.asarray(1),
        "tcn_out_w": np.ones((6, 3)) * 0.1,
        "tcn_out_b": np.zeros(6),
    }
    state = {}
    first = predict("tcn", params, np.zeros(24), state)
    second = predict("tcn", params, np.ones(24), state)
    assert first.shape == (6,)
    assert second.shape == (6,)
    assert state["tcn_history"].shape == (4, 24)
    assert not np.allclose(first, second)


def test_lnn_forward_and_state():
    params = {
        "lnn_w_in": np.ones((8, 24)) * 0.1,
        "lnn_w_hidden": np.eye(8) * 0.1,
        "lnn_b": np.zeros(8),
        "lnn_w_tau": np.zeros((8, 24)),
        "lnn_b_tau": np.zeros(8),
        "lnn_w_out": np.ones((6, 8)) * 0.1,
        "lnn_b_out": np.zeros(6),
        "lnn_dt": np.asarray(0.1),
        "lnn_tau_min": np.asarray(0.03),
        "lnn_tau_max": np.asarray(0.5),
    }
    state = {}
    first = predict("lnn", params, np.zeros(24), state)
    second = predict("lnn", params, np.ones(24), state)
    assert first.shape == (6,)
    assert second.shape == (6,)
    assert state["lnn_h"].shape == (8,)
    assert not np.allclose(first, second)


MODELS = Path(__file__).resolve().parents[1] / "models"
NAMES = (
    "legacy48",
    "mlp_s",
    "mlp_m",
    "mlp_l",
    "mlp_64",
    "mlp_128",
    "mlp_256",
    "mlp_512",
    "tcn_s",
    "tcn_m",
    "tcn_l",
    "lnn_s",
    "lnn_m",
    "lnn_l",
    "linear",
    "knn",
    "rbf",
)


def model_filename(name):
    return "neuro_policy.npz" if name == "legacy48" else f"neuro_policy_{name}.npz"


def test_release_model_inventory():
    assert {p.name for p in MODELS.glob("*.npz")} == {model_filename(n) for n in NAMES}


@pytest.mark.parametrize("name", NAMES)
def test_cli_loads_requested_model_outside_project(name, tmp_path, monkeypatch):
    """从独立工作目录启动，逐项比对控制端实际读取的模型与指定文件。"""
    monkeypatch.chdir(tmp_path)
    args = active.parse_args(["--model", name])
    assert args.model == name
    controller = VisualGuidanceController(args.algo, args.overrides)
    filename = model_filename(name)
    assert controller.cfg["neuro_policy_file"] == filename
    policy = controller._load_neuro()
    assert policy
    expected_kind, expected_params = load(MODELS / filename)
    family = "mlp" if name == "legacy48" else name.split("_")[0]
    assert policy["kind"] == expected_kind == family
    assert policy["params"].keys() == expected_params.keys()
    for key, value in expected_params.items():
        np.testing.assert_array_equal(policy["params"][key], value, err_msg=key)
    result = predict(policy["kind"], policy["params"], np.zeros(24), {})
    assert result.shape == (6,)
    assert np.isfinite(result).all()


@pytest.mark.parametrize("argv", [[], ["--version", "v4.9"], ["--algo", "neuro"]])
def test_default_model_for_each_entry(argv):
    args = active.parse_args(argv)
    assert args.algo == "neuro"
    assert args.model == "mlp_512"
    controller = VisualGuidanceController(args.algo, args.overrides)
    assert controller.cfg["neuro_policy_file"] == "neuro_policy_mlp_512.npz"


def test_legacy_file_option_selects_same_model():
    args = active.parse_args(["--set", "neuro_policy_file=neuro_policy_mlp_128.npz"])
    assert args.model == "mlp_128"
    assert args.overrides["neuro_policy_file"] == "neuro_policy_mlp_128.npz"


@pytest.mark.parametrize(
    "option, expected",
    [
        ("--list-versions", ("v4.9", "neuro")),
        ("--list-models", NAMES),
    ],
)
def test_cli_catalogue(option, expected, capsys):
    with pytest.raises(SystemExit) as error:
        active.parse_args([option])
    assert error.value.code == 0
    output = capsys.readouterr().out
    for item in expected:
        assert item in output


@pytest.mark.parametrize(
    "argv",
    [
        ["--model", "not_a_model"],
        ["--model", "tcn_s", "--set", "neuro_policy_file=neuro_policy_mlp_128.npz"],
    ],
)
def test_rejects_unknown_or_conflicting_models(argv):
    with pytest.raises(SystemExit) as error:
        active.parse_args(argv)
    assert error.value.code == 2
