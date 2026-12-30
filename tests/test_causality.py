# -*- coding: utf-8 -*-
"""检查决策前快照中的历史输入和回合重置。"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from guidance import DEFAULTS, VisualGuidanceController  # noqa: E402
from vision_imu import VisualInertialEstimator  # noqa: E402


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
    controller = VisualGuidanceController("smg", {})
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
    # 诊断读回与决策前快照逐项相同
    assert np.array_equal(features, controller._feature_snapshot)


def test_reset_clears_previous_action_and_snapshot():
    controller = VisualGuidanceController("smg", {})
    estimator = _make_estimator()
    controller.compute(_make_obs(), estimator, 0.2, previous_world_accel=np.array([1.0, 2.0, 3.0]),
                       previous_valid=True)
    controller.reset()
    assert np.allclose(controller._decision_prev_accel, 0.0)
    assert controller._feature_snapshot is None
    assert controller.last_features is None
    assert np.allclose(controller._last_accel_cmd, 0.0)


def test_fresh_episode_first_tick_uses_zero_previous():
    controller = VisualGuidanceController("smg", {})
    estimator = _make_estimator()
    controller.compute(_make_obs(), estimator, 0.2, previous_world_accel=np.zeros(3),
                       previous_valid=False)
    assert np.allclose(controller.last_features[21:24], 0.0)


def test_smg_preserves_unclipped_base_output_without_terminal_blend():
    """短距离观测下仍使用滑模基础输出，保留 ZEM 诊断。"""
    controller = VisualGuidanceController("smg", {"record_laws": True})
    estimator = _make_estimator(speed=21.0)
    estimator.acquire_age = DEFAULTS["acquire_warmup_ticks"]
    obs = _make_obs()
    obs["range_m"] = 2.0
    audit = {}
    controller.compute(obs, estimator, 0.2, diagnostics=audit)
    assert audit["action_source"] == "law_executed"
    assert not audit.get("low_speed_pp_fallback", False)
    base, = controller.last_laws
    assert 0.0 < np.linalg.norm(base) < DEFAULTS["max_accel_mps2"]
    np.testing.assert_allclose(controller.last_sent_world_accel, base, rtol=0.0, atol=1e-12)
    assert np.isclose(controller.last_features[20], np.linalg.norm(controller.last_features[17:20]))
