# -*- coding: utf-8 -*-
"""特征 / 动作字段 schema（rm01-features-v2）。

所有采集、训练、离线评估脚本都通过具名字段和版本号访问数据，避免旧版零基列号错位。
旧数据只有 f00..f23 表头，不匹配本 schema；需显式转换或标注为历史版本。
"""
from __future__ import annotations

SCHEMA_VERSION = "rm01-features-v2"

# (column_name, unit, definition)
FEATURE_SPECS = (
    ("f_time_s_norm", "1", "flight_time_s / 2.0"),
    ("f_t_go_s_norm", "1", "t_go_s / 3.0"),
    ("f_speed_norm", "1", "speed_mps / 30.0"),
    ("f_distance_norm", "1", "range_m / 30.0"),
    ("f_closing_norm", "1", "closing_mps / 30.0"),
    ("f_los_rate_norm", "1", "|los_rate_world_rad_s| / 2.0"),
    ("f_bearing_x", "1", "unit bearing, body x"),
    ("f_bearing_y", "1", "unit bearing, body y"),
    ("f_bearing_z", "1", "unit bearing, body z"),
    ("f_los_rate_body_x", "rad/s", "los_rate_body_x / 2.0 (normalized by schema)"),
    ("f_los_rate_body_y", "rad/s", "los_rate_body_y / 2.0 (normalized by schema)"),
    ("f_los_rate_body_z", "rad/s", "los_rate_body_z / 2.0 (normalized by schema)"),
    ("f_velocity_x", "1", "velocity_world_x / 30.0"),
    ("f_velocity_y", "1", "velocity_world_y / 30.0"),
    ("f_velocity_z", "1", "velocity_world_z / 30.0"),
    ("f_pixel_u_norm", "1", "pixel_u / image_width"),
    ("f_pixel_v_norm", "1", "pixel_v / image_height"),
    ("f_zem_x", "m", "world ZEM x"),
    ("f_zem_y", "m", "world ZEM y"),
    ("f_zem_z", "m", "world ZEM z"),
    ("f_zem_norm", "m", "|ZEM|"),
    ("f_prev_ax_norm", "1", "previous_tick_sent_world_accel_x / 25.0"),
    ("f_prev_ay_norm", "1", "previous_tick_sent_world_accel_y / 25.0"),
    ("f_prev_az_norm", "1", "previous_tick_sent_world_accel_z / 25.0"),
)
FEATURE_NAMES = tuple(name for name, _, _ in FEATURE_SPECS)
FEATURE_DIM = len(FEATURE_SPECS)
ACTION_NAMES = ("sent_fx_N", "sent_fy_N", "sent_fz_N", "sent_mx_Nm", "sent_my_Nm", "sent_mz_Nm")


def validate_header(header):
    """校验 v2 特征表头包含全部具名特征列（允许额外列）。"""
    if not header or not all(header) or len(set(header)) != len(header):
        raise ValueError("特征表含空列名或重复列名")
    missing = [name for name in FEATURE_NAMES if name not in header]
    if missing:
        raise ValueError(f"特征表缺少 v2 字段：{missing}")
    for name in ("scenario_id", "controller_id", "control_tick", "frame_id"):
        if name not in header:
            raise ValueError(f"特征表缺少身份字段：{name}")
    return True


def row_features(row):
    """按具名字段取 24 维输入；缺列立即报错。"""
    try:
        values = [float(row[name]) for name in FEATURE_NAMES]
    except KeyError as exc:
        raise ValueError(f"行缺少特征列：{exc}") from exc
    return values


def legacy_to_v2_header():
    raise NotImplementedError("旧 f00..f23 表头需通过显式映射转换，不自动猜测")


def validate_feature_values(values):
    """向量模长一致性：f_zem_norm 应等于三维 ZEM 的模。"""
    import math

    if len(values) != FEATURE_DIM:
        raise ValueError(f"特征维度应为 {FEATURE_DIM}，实际 {len(values)}")
    zem = values[17:20]
    norm_value = values[20]
    expected = math.sqrt(sum(v * v for v in zem))
    if abs(expected - norm_value) > 1e-5 * max(1.0, expected):
        raise ValueError(f"ZEM 模长不一致：norm={norm_value}, |zem|={expected}")
    return True
