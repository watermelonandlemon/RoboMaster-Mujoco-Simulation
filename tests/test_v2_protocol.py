# -*- coding: utf-8 -*-
"""v2 字段 schema 与 v4.9 特征向量一致性测试。"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feature_schema import (FEATURE_NAMES, FEATURE_DIM, validate_header,
                            validate_feature_values, row_features)  # noqa: E402
from guidance import VisualGuidanceController, DEFAULTS  # noqa: E402
from vision_imu import VisualInertialEstimator  # noqa: E402


def _header():
    return ["scenario_id", "controller_id", "control_tick", "frame_id"] + list(FEATURE_NAMES)


def test_schema_header_and_row_roundtrip():
    header = _header()
    assert validate_header(header)
    row = {name: 0.0 for name in header}
    row.update({"scenario_id": "s", "controller_id": "c", "control_tick": "0", "frame_id": "1"})
    row["f_zem_x"], row["f_zem_y"], row["f_zem_z"] = 0.3, 0.4, 0.0
    row["f_zem_norm"] = 0.5
    values = row_features(row)
    assert len(values) == FEATURE_DIM == 24
    assert validate_feature_values(values)
    assert values[17:21] == [0.3, 0.4, 0.0, 0.5]


def test_schema_rejects_missing_identity_or_bad_norm():
    header = _header()
    with pytest.raises(ValueError):
        validate_header(header[1:])  # 缺 scenario_id
    with pytest.raises(ValueError):
        validate_header([name for name in header if name != "f_zem_norm"])
    values = [0.0] * 24
    values[17:20] = [1.0, 0.0, 0.0]
    values[20] = 2.0
    with pytest.raises(ValueError):
        validate_feature_values(values)


def test_guidance_feature_vector_matches_schema_order():
    cfg = dict(DEFAULTS)
    est = VisualInertialEstimator(cfg)
    est.update_imu({"time_s": 0.1, "data": {"angular_velocity_body_rad_s": [0, 0, 0],
                                            "acceleration_body_mps2": [0, 0, -9.81],
                                            "acceleration_valid": True}})
    obs = {"bearing_body": np.array([1.0, 0.0, 0.0]),
           "los_rate_body": np.array([0.01, 0.0, 0.0]), "range_m": 6.0,
           "range_rate_mps": -10.0, "range_rate_valid": True,
           "pixel": (320.0, 240.0), "image_size": (640, 480), "bbox": (315, 235, 10, 12)}
    controller = VisualGuidanceController("neuro", {})
    controller.compute(obs, est, 0.2, previous_world_accel=np.zeros(3), previous_valid=False)
    values = list(controller.last_features)
    assert len(values) == FEATURE_DIM
    assert validate_feature_values(values)
    assert np.isclose(values[17] ** 2 + values[18] ** 2 + values[19] ** 2, values[20] ** 2, atol=1e-9)
