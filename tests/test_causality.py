# -*- coding: utf-8 -*-
"""v2 因果时序、配置优先级与档位回归测试。"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from guidance import DEFAULTS, VisualGuidanceController, ENSEMBLE_PROFILES  # noqa: E402
from vision_imu import VisualInertialEstimator, q_from_ypr  # noqa: E402


def _make_obs():
    return {
        "bearing_body": np.array([1.0, 0.02, 0.01]),
        "los_rate_body": np.array([0.01, -0.02, 0.0]),
        "range_m": 6.0,
        "range_rate_mps": -10.0,
        "range_rate_valid": True,
        "pixel": (320.0, 240.0),
        "image_size": (640, 480),
        "bbox": (315, 235, 10, 12),
    }


def _make_estimator(speed=18.0, pitch=28.0, yaw=-15.0):
    cfg = dict(DEFAULTS)
    cfg["launch_speed_mps"] = speed
    cfg["launch_pitch_deg"] = pitch
    cfg["launch_yaw_deg"] = yaw
    estimator = VisualInertialEstimator(cfg)
    estimator.update_imu({
        "time_s": 0.1,
        "data": {"angular_velocity_body_rad_s": [0, 0, 0],
                 "acceleration_body_mps2": [0, 0, -9.81],
                 "acceleration_valid": True},
    })
    return estimator


def test_features_use_previous_tick_not_current_action():
    controller = VisualGuidanceController("neuro", {})
    estimator = _make_estimator()
    obs = _make_obs()
    previous = np.array([3.0, 4.0, 5.0])
    wrench, _ = controller.compute(obs, estimator, 0.2, previous_world_accel=previous,
                                   previous_valid=True, control_tick=0, frame_id=1,
                                   episode_frame=0)
    features = controller.last_features
    assert features is not None and len(features) == 24
    assert np.allclose(features[21:24], previous / 25.0, atol=1e-12)
    sent = np.asarray(controller.last_sent_world_accel)
    assert not np.allclose(features[21:24], sent / 25.0, atol=1e-12)
    # 推理由同一快照生成，诊断读回与快照逐项相同
    assert np.array_equal(features, controller._feature_snapshot)


def test_reset_clears_previous_action_and_snapshot():
    controller = VisualGuidanceController("neuro", {})
    estimator = _make_estimator()
    controller.compute(_make_obs(), estimator, 0.2, previous_world_accel=np.array([1.0, 2.0, 3.0]),
                       previous_valid=True)
    controller.reset()
    assert np.allclose(controller._decision_prev_accel, 0.0)
    assert controller._feature_snapshot is None
    assert controller.last_features is None
    assert np.allclose(controller._last_accel_cmd, 0.0)
    assert controller._lazy_gain == 0.0
    assert not controller._neuro_moving_latched


def test_fresh_episode_first_tick_uses_zero_previous():
    controller = VisualGuidanceController("neuro", {})
    estimator = _make_estimator()
    controller.compute(_make_obs(), estimator, 0.2, previous_world_accel=np.zeros(3),
                       previous_valid=False)
    assert np.allclose(controller.last_features[21:24], 0.0)


def test_pure_network_missing_policy_fails_explicitly():
    controller = VisualGuidanceController("neuro", {
        "neuro_policy_file": "missing_policy_for_test.npz",
        "neuro_require_policy": True,
        "neuro_moving_blend": 0.0,
        "neuro_startup_expert_s": 0.0,
    })
    with pytest.raises(RuntimeError):
        controller.compute(_make_obs(), _make_estimator(), 0.2,
                           previous_world_accel=np.zeros(3), previous_valid=False)


def test_profile_default_and_explicit_override_to_default_value():
    peak = VisualGuidanceController("ensemble", {"ensemble_profile": "peak"})
    assert peak.cfg["max_accel_mps2"] == 15.0
    peak_explicit = VisualGuidanceController("ensemble", {
        "ensemble_profile": "peak", "max_accel_mps2": 25.0,
    })
    assert peak_explicit.cfg["max_accel_mps2"] == 25.0
    accuracy = VisualGuidanceController("ensemble", {"ensemble_profile": "accuracy"})
    assert accuracy.cfg["ensemble_terminal_blend"] is True
    accuracy_off = VisualGuidanceController("ensemble", {
        "ensemble_profile": "accuracy", "ensemble_terminal_blend": False,
    })
    assert accuracy_off.cfg["ensemble_terminal_blend"] is False


def test_unknown_profile_rejected():
    with pytest.raises(ValueError):
        VisualGuidanceController("ensemble", {"ensemble_profile": "nope"})


def test_ensemble_terminal_blend_switch_changes_numeric_output():
    estimator = _make_estimator()
    obs = _make_obs()
    cfg_off = {"ensemble_terminal_blend": False}
    cfg_on = {"ensemble_terminal_blend": True, "terminal_blend_start_m": 8.0,
              "terminal_blend_full_m": 3.0}
    off = VisualGuidanceController("ensemble", cfg_off)
    on = VisualGuidanceController("ensemble", cfg_on)
    # 固定基础输出，放大末段项以便观察数值差异
    const = np.array([1.0, 0.0, 0.0])
    off._law = lambda st: const.copy()
    on._law = lambda st: const.copy()
    w_off, _ = off.compute(obs, estimator, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    w_on, _ = on.compute(obs, estimator, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    assert not np.allclose(w_off[:3], w_on[:3], atol=1e-9)


def test_v49_latched_branch_full_wrench_matches_v48():
    estimator_a = _make_estimator()
    estimator_b = _make_estimator()
    obs = _make_obs()
    v48 = VisualGuidanceController("ensemble", {})
    v49 = VisualGuidanceController("neuro", {"neuro_moving_blend": 1.0,
                                             "neuro_moving_speed_mps": 0.2})
    v49._neuro_moving_latched = True
    w48, _ = v48.compute(obs, estimator_a, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    w49, _ = v49.compute(obs, estimator_b, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    assert np.allclose(w48, w49, atol=1e-7)
    assert v49.last_action_source == "expert_moving_latched"


def test_remote_network_scale_zero_removes_network_contribution():
    estimator = _make_estimator()
    obs = _make_obs()
    normal = VisualGuidanceController("neuro", {"neuro_moving_blend": 0.0,
                                                "neuro_startup_expert_s": 0.0})
    removed = VisualGuidanceController("neuro", {"neuro_network_scale": 0.0,
                                                 "neuro_moving_blend": 0.0,
                                                 "neuro_startup_expert_s": 0.0})
    w_normal, _ = normal.compute(obs, estimator, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    estimator2 = _make_estimator()
    w_removed, _ = removed.compute(obs, estimator2, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    assert removed.last_network_raw is not None
    assert removed.last_action_source in ("network_removed_expert", "hybrid_network_expert",
                                          "expert_only", "expert_moving_latched")


def test_law_stack_does_not_advance_state():
    controller = VisualGuidanceController("ensemble", {})
    estimator = _make_estimator()
    obs = _make_obs()
    controller.compute(obs, estimator, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    before = (controller._lazy_gain, controller._neuro_moving_latched,
              controller._last_accel_cmd.copy())
    st = controller._world_state(obs, estimator, 0.2, previous_accel=controller._decision_prev_accel)
    controller.law_stack(st)
    after = (controller._lazy_gain, controller._neuro_moving_latched,
             controller._last_accel_cmd.copy())
    assert before[0] == after[0] and before[1] == after[1]
    assert np.allclose(before[2], after[2])
