# -*- coding: utf-8 -*-
"""v4.9 策略族：纯 NumPy 前向，统一接口。

kind：
  mlp / linear / knn / rbf  单帧模型
  tcn                      时序卷积网络，维护最近 K 帧特征
  lnn                      液态神经网络，维护连续时间隐状态
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

KINDS = ("mlp", "linear", "knn", "rbf", "tcn", "lnn")


# 文件名、模型种类和切换模式与训练环境无关。
MODEL_DIR = Path(__file__).resolve().parent / "models"
DEFAULT_MODEL = "mlp_512"
MODEL_FILES = {"legacy48": "neuro_policy.npz"}
MODEL_FILES.update(
    {
        name: f"neuro_policy_{name}.npz"
        for name in (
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
    }
)

# 沿用历史单模型对照的配置，禁用专家混合。默认混合模式不覆盖这些参数。
MODEL_ONLY = {
    "neuro_moving_blend": 0.0,
    "neuro_startup_expert_s": 0.0,
    "neuro_expert_blend": 0.0,
    "neuro_require_policy": True,
    "neuro_moving_speed_mps": 1000.0,
}


def _standardize(x, params):
    if "in_mean" in params and "in_std" in params:
        return (x - params["in_mean"]) / np.maximum(params["in_std"], 1e-6)
    return x


def _conv1d(x, weight, bias, dilation):
    """单层 cross-correlation，x:(C,K), weight:(O,C,K)。"""
    kernel = weight.shape[2]
    padding = dilation * (kernel - 1) // 2
    padded = np.pad(x, ((0, 0), (padding, padding)))
    out = np.zeros((weight.shape[0], x.shape[1]), dtype=float)
    for channel in range(weight.shape[0]):
        for tap in range(kernel):
            out[channel] += (
                weight[channel, :, tap] @ padded[:, tap * dilation : tap * dilation + x.shape[1]]
            )
    return out + bias[:, None]


def _tcn_forward(params, features, state):
    x = _standardize(np.asarray(features, dtype=float), params)
    if x.ndim == 1:
        length = int(params["tcn_length"])
        if "tcn_history" not in state:
            state["tcn_history"] = np.tile(x, (length, 1))
        else:
            history = state["tcn_history"]
            history[:-1] = history[1:]
            history[-1] = x
        sequence = state["tcn_history"].copy()
    else:
        sequence = x
        state["tcn_history"] = sequence[-int(params["tcn_length"]) :].copy()
    sequence = sequence.T
    layers = int(params["tcn_layers"])
    for layer in range(layers):
        sequence = np.tanh(
            _conv1d(
                sequence,
                params[f"tcn_w{layer}"],
                params[f"tcn_b{layer}"],
                int(params[f"tcn_dilation{layer}"]),
            )
        )
    return params["tcn_out_w"] @ sequence[:, -1] + params["tcn_out_b"]


def _lnn_forward(params, features, state):
    x = _standardize(np.asarray(features, dtype=float), params)
    hidden_size = params["lnn_w_in"].shape[0]
    h = state.get("lnn_h")
    if h is None:
        h = np.zeros(hidden_size, dtype=float)
    sequence = x[None, :] if x.ndim == 1 else x
    dt = float(params.get("lnn_dt", 0.1))
    tau_min = float(params.get("lnn_tau_min", 0.03))
    tau_max = float(params.get("lnn_tau_max", 0.5))
    for row in sequence:
        tau = 1.0 / (
            1.0 + np.exp(-np.clip(params["lnn_w_tau"] @ row + params["lnn_b_tau"], -30, 30))
        )
        tau = tau_min + (tau_max - tau_min) * tau
        drive = np.tanh(params["lnn_w_in"] @ row + params["lnn_w_hidden"] @ h + params["lnn_b"])
        h = h + dt * (-h + drive) / tau
        h = np.clip(h, -5.0, 5.0)
    state["lnn_h"] = h
    return params["lnn_w_out"] @ h + params["lnn_b_out"]


def predict(kind, params, features, state=None):
    state = state if state is not None else {}
    if kind == "mlp":
        x = _standardize(np.asarray(features, dtype=float), params)
        z1 = np.tanh(x @ params["w1"].T + params["b1"])
        z2 = np.tanh(z1 @ params["w2"].T + params["b2"])
        return z2 @ params["w3"].T + params["b3"]
    if kind == "linear":
        x = _standardize(np.asarray(features, dtype=float), params)
        return x @ params["w"].T + params["b"]
    if kind == "knn":
        x = _standardize(np.asarray(features, dtype=float), params)
        centers, actions = params["centers"], params["actions"]
        k = int(min(max(1, params.get("k", 5)), len(centers)))
        distance = np.sum((centers - x) ** 2, axis=1)
        index = np.argpartition(distance, k - 1)[:k]
        weight = 1.0 / np.maximum(np.sqrt(distance[index]), 1e-6)
        weight /= np.sum(weight)
        return weight @ actions[index]
    if kind == "rbf":
        x = _standardize(np.asarray(features, dtype=float), params)
        distance = np.sum((params["centers"] - x) ** 2, axis=1)
        phi = np.exp(-float(params["beta"]) * distance)
        return phi @ params["w"].T + params["b"]
    if kind == "tcn":
        return _tcn_forward(params, features, state)
    if kind == "lnn":
        return _lnn_forward(params, features, state)
    raise ValueError(f"未知策略类型：{kind}")


def load(path):
    with np.load(path, allow_pickle=False) as data:
        kind = str(data["kind"]) if "kind" in data.files else "mlp"
        params = {key: np.asarray(data[key], dtype=float) for key in data.files if key != "kind"}
        if "k" in params:
            params["k"] = int(params["k"])
    return kind, params
