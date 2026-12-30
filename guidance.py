# -*- coding: utf-8 -*-
"""v4.9 仿真控制器。保留神经模型、v4.8 综合控制器和共用的视觉惯性计算。"""
import math
import numpy as np

# 相机光轴在飞行机体系就是机头 +X（CAMERA_TO_FLIGHT 把 (0,0,-1) 映射到 (1,0,0)）
X_AXIS = np.array([1.0, 0.0, 0.0])

ALGORITHMS = {
    "los": "视线角基准制导",
    "pure_pursuit": "纯追踪法（视觉惯性版）",
    "lead_pursuit": "前置追踪法（视觉惯性版）",
    "pn": "比例导引 PN（视觉惯性版）",
    "apn": "增广比例导引 APN（视觉惯性版）",
    "zem": "零控脱靶量 ZEM（视觉惯性版）",
    "mpc": "有限时域线性 MPC（视觉惯性版）",
    "smg": "滑模制导 SMG（视觉惯性版）",
    "minimal": "最小修正制导（只补零控脱靶量，指令通常 <1.5 m/s²）",
    "ensemble": "懒综合制导（七律加权 + 最小干预门控）",
    "neuro": "模型与专家混合策略",
}
# 参与 v4.8 综合的七个基础律（顺序固定，便于复算）
ENSEMBLE_BASE = ("pure_pursuit", "lead_pursuit", "pn", "apn", "zem", "mpc", "smg")
DEFAULTS = {
    # 视觉与执行器
    "max_accel_mps2": 25.0,
    "mass_kg_reference": 0.3,
    # 保视力矩环：目标接近图像边缘时才用小力矩把机头轻轻带回，避免相机先丢目标。
    # 力矩按边缘距离渐增，不在目标居中时持续拧动机体。
    "minimal_miss_tolerance_m": 0.03,
    "minimal_max_accel_mps2": 8.0,
    "minimal_min_tgo_s": 0.05,
    "look_at_enable": False,
    "look_at_deadband_deg": 28.0,
    "look_at_edge_margin_px": 48.0,
    "look_at_gain": 0.004,
    "look_at_damping": 0.002,
    "max_torque_nm": 0.004,
    # 发射先验：**必须与 Project01 面板一致**。面板默认值是 28.5°/−15.2°，
    # 所以默认先验也取这两个数；若你把面板改成标定瞄准值（27.0/−15.25），
    # 请用 --launch-pitch 27 --launch-yaw -15.25 对齐，否则先验误差会变成
    # 速度方向误差、放大 ω（实测 1.5° 先验误差即对应 1.5° 方向误差）。
    "launch_speed_mps": 18.0,
    "launch_yaw_deg": -15.2,
    "launch_pitch_deg": 28.5,
    "launch_roll_deg": 0.0,
    "green_feature_size_world_m": (0.01988, 0.0570, 0.055184),
    # 渲染实测标定：有效尺寸 ≈ 87.5 mm（1~15 px 的 bbox 都落在这条线上；
    # h=2 px 时量化误差仍可达 ±25%）。像素尺寸是允许的传感器量测，下面用较大的
    # 噪声送入 EKF，绝不把它当作精确距离或仿真真值。
    "green_feature_scale": 1.35,
    "use_pixel_range_measurement": True,
    "pixel_range_sigma_ratio": 0.30,
    "pixel_range_sigma_floor_m": 0.20,
    # 发射点是唯一允许的世界系初值。在线位置和速度只由 IMU 积分估计，
    # 不使用靶座世界坐标或 dart/state / dart/vision_gt 真值。
    "use_launch_position": True,
    "initial_range_guess_m": 30.0,
    "initial_range_sigma_m": 15.0,
    "initial_speed_sigma": 3.0,
    "launch_position_world_m": (1.0, 14.2, 0.75),
    "max_range_m": 100.0,
    "green_to_collision_offset_world_m": (0.091096, 0.0, 0.079424),
    # 抗锁错：搜索窗口半宽（px）与距离一致性门限，见 vision_imu 与包内 README
    "roi_radius_px": 12.0,
    "min_area_px": 3,
    "range_gate_ratio": 0.30,
    "range_gate_closing_mps": 60.0,
    "gate_memory_s": 0.5,
    # 目标刚被捕获后，滤波状态还在收敛（ω 误差最大），先空转几拍再给力；
    # 实测：不预热时视觉闭环反而把一条本来只差 119 mm 的弹道推到 500+ mm。
    "acquire_warmup_ticks": 2,
    "terminal_blend_start_m": 8.0,
    "terminal_blend_full_m": 3.0,
    "terminal_deadband_m": 0.05,
    "natural_guard_enable": False,
    "natural_guard_deadband_m": 0.12,
    "natural_guard_full_m": 0.25,
    "low_speed_pp_fallback_mps": 19.0,
    # ---- v4.8：七律加权综合 + 最小干预门控 ----
    # 权重只决定"必须用力时"的方向，用量大小由 ZEM 缺口决定，因此天然偏向省力。
    "ensemble_weights": {
        "pure_pursuit": 0.4993827479874576,
        "lead_pursuit": 0.051182807056868555,
        "pn": 0.20245139751785834,
        "apn": 0.02271250420679218,
        "zem": 0.1402449445877258,
        "mpc": 0.0037250598668772446,
        "smg": 0.08030053877642022,
    },
    "lazy_deadband_m": 0.05,
    "lazy_full_m": 0.30,
    "lazy_smoothing": 0.55,  # 缩放系数的一阶平滑，抑制拍间抖动
    # v4.8 目标档位：lazy/accuracy/robust/peak/terminal，见 ENSEMBLE_PROFILES。
    "ensemble_profile": "lazy",
    "ensemble_terminal_blend": False,
    # ---- v4.9：神经网络策略 ----
    "neuro_policy_file": "neuro_policy_mlp_512.npz",
    "neuro_fallback_algo": "ensemble",
    "neuro_force_deadband": 0.02,
    "neuro_torque_deadband": 0.10,
    "neuro_lazy_deadband_m": 0.02,
    "neuro_lazy_full_m": 0.15,
    "neuro_expert_blend": 0.2,
    "neuro_startup_expert_s": 0.30,
    "neuro_moving_speed_mps": 0.2,
    "neuro_moving_blend": 1.0,
    "neuro_require_policy": False,
    "neuro_network_scale": 1.0,
    "lead_pp_deadband_mps": 1.5,
    "lead_pp_full_mps": 2.5,
    "apn_accel_deadband_mps": 0.5,
    "apn_accel_full_mps": 1.5,
    "apn_target_accel_gain": 0.0,
    # 视觉反哺速度：把滤波相对速度反馈给飞镖速度估计。实测在当前 EKF 下是近空操作
    # （滤波 v 与 -v_m 只差测量修正量，闭环数字与关闭时逐位相同），默认关闭，保留开关备后续用。
    "velocity_feedback_gain": 0.0,
    # ω 来源混合：0 = 纯滤波反推（cross(r,v)/r²），1 = 纯视线差分+陀螺补偿。
    # 单条轨迹上纯差分中位误差略小（17.4% vs 18.9%），但闭环明显更差（PN 182→502 mm）：
    # 差分噪声被制导律放大，故默认保持滤波反推。
    "los_rate_blend": 0.0,
    # 近距离时用实测距离沿视线回校航位推算位置。实测收益 <5%（180→184 mm），默认关闭。
    "position_calibration_gain": 0.0,
    # —— 以下与上游 v3.1–v3.7 的 DEFAULT_PARAMS 逐项一致 ——
    "pure_pursuit_gain": 2.0,
    "pure_pursuit_max_gain": 8.0,
    "lead_max_weight": 0.25,  # v4.1/v4.2
    "pure_pursuit_gravity_comp_gain": 1.0,  # 抵消纯追踪几何转弯的重力分量
    "navigation_constant": 3.0,  # v3.3/v3.4
    "gravity_world_mps2": (0.0, 0.0, -9.81),  # v3.3 及以后
    "sliding_lambda": 1.0,
    "sliding_gain": 3.0,  # v4.7
    "sliding_boundary_mps": 0.15,
    "max_lead_s": 0.4,
    "target_y_bounds_m": (7.22, 7.78),
    "mpc_steps": 20,
    "mpc_q_position": 0.3,
    "mpc_q_velocity": 0.03,
    "mpc_q_terminal_position": 1000000.0,
    "mpc_q_terminal_velocity": 0.5,
    "mpc_r_control": 1.5,
}
NEURO_FEATURE_DIM = 24
TICK_AUDIT_VERSION = "rm01-tick-audit-v1"
EPS = 1e-9

# v4.8 目标档位：同一个综合律，按不同优化目标配不同参数。
# lazy 与历史默认值逐项一致，保证"原懒目标参数保留"。
ENSEMBLE_PROFILES = {
    # 懒：最小化累计主动力与轨迹偏离，缺口小就不干预。
    "lazy": {
        "ensemble_weights": {
            "pure_pursuit": 0.4993827479874576,
            "lead_pursuit": 0.051182807056868555,
            "pn": 0.20245139751785834,
            "apn": 0.02271250420679218,
            "zem": 0.1402449445877258,
            "mpc": 0.0037250598668772446,
            "smg": 0.08030053877642022,
        },
        "lazy_deadband_m": 0.05,
        "lazy_full_m": 0.30,
        "lazy_smoothing": 0.55,
        "ensemble_terminal_blend": False,
    },
    # 精度：最大化终点余量。更早介入、更小死区，重在末段把预测脱靶压到最小。
    "accuracy": {
        "ensemble_weights": {
            "pure_pursuit": 0.10,
            "lead_pursuit": 0.05,
            "pn": 0.30,
            "apn": 0.10,
            "zem": 0.30,
            "mpc": 0.05,
            "smg": 0.10,
        },
        "lazy_deadband_m": 0.02,
        "lazy_full_m": 0.12,
        "lazy_smoothing": 0.70,
        "ensemble_terminal_blend": True,
        "terminal_blend_start_m": 6.0,
        "terminal_blend_full_m": 2.5,
    },
    # 鲁棒：抗估计噪声与目标机动。多用视线角速度反馈（PN/SMG），并加大平滑抑制抖动。
    "robust": {
        "ensemble_weights": {
            "pure_pursuit": 0.12,
            "lead_pursuit": 0.08,
            "pn": 0.32,
            "apn": 0.06,
            "zem": 0.17,
            "mpc": 0.00,
            "smg": 0.25,
        },
        "lazy_deadband_m": 0.03,
        "lazy_full_m": 0.25,
        "lazy_smoothing": 0.35,
        "ensemble_terminal_blend": False,
    },
    # 峰值：压低单拍峰值力、避免 25 m/s² 饱和。限制加速度上限并强平滑。
    "peak": {
        "ensemble_weights": {
            "pure_pursuit": 0.34,
            "lead_pursuit": 0.08,
            "pn": 0.14,
            "apn": 0.04,
            "zem": 0.14,
            "mpc": 0.06,
            "smg": 0.20,
        },
        "lazy_deadband_m": 0.06,
        "lazy_full_m": 0.35,
        "lazy_smoothing": 0.30,
        "ensemble_terminal_blend": False,
        "max_accel_mps2": 15.0,
    },
    # 末段：只在接近靶面时加强修正，适合目标末段机动；其余时间保持省力。
    "terminal": {
        "ensemble_weights": {
            "pure_pursuit": 0.12,
            "lead_pursuit": 0.08,
            "pn": 0.28,
            "apn": 0.07,
            "zem": 0.33,
            "mpc": 0.02,
            "smg": 0.10,
        },
        "lazy_deadband_m": 0.02,
        "lazy_full_m": 0.10,
        "lazy_smoothing": 0.65,
        "ensemble_terminal_blend": True,
        "terminal_blend_start_m": 4.0,
        "terminal_blend_full_m": 1.8,
    },
}
ENSEMBLE_PROFILE_NAMES = tuple(ENSEMBLE_PROFILES)


def norm(v):
    return float(np.linalg.norm(v))


def unit(v):
    n = norm(v)
    return np.asarray(v, dtype=float) / n if n > 1e-10 else np.array([1.0, 0.0, 0.0])


def dot(a, b):
    return float(np.dot(a, b))


def cross(a, b):
    return np.cross(a, b)


def scale(v, k):
    return np.asarray(v, dtype=float) * float(k)


def add(a, b):
    return np.asarray(a, dtype=float) + np.asarray(b, dtype=float)


def sub(a, b):
    return np.asarray(a, dtype=float) - np.asarray(b, dtype=float)


def clamp(v, low, high):
    return max(low, min(high, v))


def proj(v, axis):
    axis = unit(axis)
    return np.asarray(v, dtype=float) - axis * dot(v, axis)


def quat_to_matrix(q):
    w, x, y, z = [float(t) for t in q]
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        raise ValueError("invalid quaternion")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _intercept_time(relative_position, target_velocity, missile_speed):
    """v3.2 的恒定速度拦截时间（最早正根）。"""
    r = np.asarray(relative_position, dtype=float)
    vt = np.asarray(target_velocity, dtype=float)
    a = dot(vt, vt) - missile_speed * missile_speed
    b = 2.0 * dot(r, vt)
    c = dot(r, r)
    roots = []
    if abs(a) < 1e-9:
        if abs(b) > 1e-9:
            t = -c / b
            if t > 0.0:
                roots.append(t)
    else:
        disc = b * b - 4.0 * a * c
        if disc >= 0.0:
            root = math.sqrt(disc)
            roots.extend(t for t in ((-b - root) / (2.0 * a), (-b + root) / (2.0 * a)) if t > 0.0)
    if roots:
        return clamp(min(roots), 0.02, 3.0)
    return clamp(norm(r) / max(missile_speed, 1.0), 0.02, 3.0)


def _pn_acceleration(
    relative_position, relative_velocity, velocity_hat, closing_speed, navigation_constant
):
    if closing_speed <= 0.0:
        return np.zeros(3)
    r2 = max(dot(relative_position, relative_position), 1e-9)
    omega = cross(relative_position, relative_velocity) / r2
    return cross(omega, velocity_hat) * (navigation_constant * closing_speed)


def _mpc_gains(t_go, params):
    """v3.6 的有限时域 LQT 增益（逐式照搬）。"""
    steps = max(4, int(params["mpc_steps"]))
    dt = t_go / steps
    q0, q1 = params["mpc_q_position"], params["mpc_q_velocity"]
    r = float(params["mpc_r_control"])
    if not math.isfinite(r) or r <= 0.0:
        raise ValueError("mpc_r_control 必须为有限正数")
    p00, p01, p11 = params["mpc_q_terminal_position"], 0.0, params["mpc_q_terminal_velocity"]
    if not all(math.isfinite(x) and x >= 0.0 for x in (q0, q1, p00, p11)):
        raise ValueError("MPC 状态权重必须为非负有限数")
    l0 = l1 = 0.0
    b0, b1 = -0.5 * dt * dt, -dt
    for _ in range(steps):
        pb0, pb1 = p00 * b0 + p01 * b1, p01 * b0 + p11 * b1
        h = r + b0 * pb0 + b1 * pb1
        m0, m1 = pb0, dt * pb0 + pb1
        f0, f1 = l0 - pb0, l1 - pb1
        k0, k1, kd = m0 / h, m1 / h, (b0 * f0 + b1 * f1) / h
        l0, l1 = f0 - m0 * kd, dt * f0 + f1 - m1 * kd
        p00, p01, p11 = (
            q0 + p00 - m0 * k0,
            dt * p00 + p01 - m0 * k1,
            q1 + dt * dt * p00 + 2 * dt * p01 + p11 - m1 * k1,
        )
    return k0, k1, kd


def _closest_approach_time(
    relative_position, relative_velocity, relative_acceleration, max_time=2.5
):
    """返回预测自由弹道的最小脱靶时刻；求 |r+v*t+0.5*a*t^2| 的稳定点。"""
    r = np.asarray(relative_position, dtype=float)
    v = np.asarray(relative_velocity, dtype=float)
    a = np.asarray(relative_acceleration, dtype=float)
    a2 = float(dot(a, a))
    va = float(dot(v, a))
    rv = float(dot(r, v))
    vv_ra = float(dot(v, v) + dot(r, a))
    if a2 < 1e-12:
        coefficients = [3.0 * va, 2.0 * vv_ra, 2.0 * rv]
    else:
        coefficients = [a2, 3.0 * va, 2.0 * vv_ra, 2.0 * rv]
    coefficients = [value for value in coefficients if abs(value) > 1e-12]
    candidates = [0.02]
    if len(coefficients) >= 2:
        try:
            for root in np.roots(coefficients):
                if abs(root.imag) < 1e-7 and 0.02 < root.real <= max_time:
                    candidates.append(float(root.real))
        except (ValueError, np.linalg.LinAlgError):
            pass

    def miss_squared(time_s):
        point = r + v * time_s + 0.5 * a * time_s * time_s
        return float(dot(point, point))

    return min(candidates, key=miss_squared)


class VisualGuidanceController:
    def __init__(self, algorithm, config=None):
        if algorithm not in ALGORITHMS:
            raise ValueError(f"unknown algorithm: {algorithm}")
        self.algorithm = algorithm
        requested = dict(config or {})
        profile = str(requested.get("ensemble_profile", DEFAULTS.get("ensemble_profile", "lazy")))
        if profile not in ENSEMBLE_PROFILES:
            raise ValueError(f"未知 v4.8 目标档位：{profile}；可选 {ENSEMBLE_PROFILE_NAMES}")
        base = dict(DEFAULTS)
        base.update(ENSEMBLE_PROFILES[profile])
        # 调用方传入的键一律视为显式覆盖，包括"显式覆盖回默认值"的情况。
        # active.py 只传用户覆盖项；直接传整份 DEFAULTS 的旧调用方不会启用档位参数。
        base.update(requested)
        base["ensemble_profile"] = profile
        self.cfg = base
        self.last_los_rate = None
        self.last_time = None
        self.target_velocity = np.zeros(3)
        self.target_acceleration = np.zeros(3)
        self._target_velocity_prev = None
        self._target_time = None
        self._lazy_gain = 0.0
        self._neuro = None
        self._neuro_torque = None
        self._last_accel_cmd = np.zeros(3)
        self._neuro_runtime_state = {}
        self._neuro_last_time = None
        self._neuro_moving_latched = False
        self._measured_launch_speed = None
        self._obs = None
        self._est = None
        self._now = 0.0
        self.last_features = None
        self.last_shadow_action = None
        self.last_network_raw = None
        self.last_policy_blend = 0.0
        self.last_action_source = ""
        self.last_sent_world_accel = np.zeros(3)
        self._feature_snapshot = None
        self._decision_prev_accel = np.zeros(3)
        self._decision_prev_valid = False
        self._neuro_expert_full = False

    def reset(self):
        self.last_los_rate = None
        self.last_time = None
        self.target_velocity = np.zeros(3)
        self.target_acceleration = np.zeros(3)
        self._target_velocity_prev = None
        self._target_time = None
        self._lazy_gain = 0.0
        self._neuro_torque = None
        self._last_accel_cmd = np.zeros(3)
        self._neuro_runtime_state = {}
        self._neuro_last_time = None
        self._neuro_moving_latched = False
        self._measured_launch_speed = None
        self.last_features = None
        self.last_shadow_action = None
        self.last_network_raw = None
        self.last_policy_blend = 0.0
        self.last_action_source = ""
        self.last_sent_world_accel = np.zeros(3)
        self._feature_snapshot = None
        self._decision_prev_accel = np.zeros(3)
        self._decision_prev_valid = False
        self._neuro_expert_full = False

    def _world_state(self, observation, estimator, time_s, previous_accel=None):
        """把视觉量还原成上游公式需要的世界系相对状态。"""
        rotation = quat_to_matrix(estimator.q)
        los = unit(np.dot(rotation, np.asarray(observation["bearing_body"], dtype=float)))
        v_m = np.asarray(estimator.velocity_world, dtype=float)
        speed = norm(v_m)
        distance = max(float(observation["range_m"]), 1e-6)
        closing = -float(observation.get("range_rate_mps", 0.0))
        omega_world = np.dot(rotation, np.asarray(observation["los_rate_body"], dtype=float))
        v_rel = -closing * los + distance * cross(omega_world, los)
        v_t = v_m + v_rel
        # 目标加速度：按上游 TargetMotionEstimator 的口径做差分。
        # 加两道闸门：只在时间步正常时更新；单步反推出的加速度超过 50 m/s² 视为跳变（多半是
        # 观测断档、目标被重新捕获或回合切换），不采信，避免污染 APN/MPC/ZEM/SMG。
        if self._target_velocity_prev is not None and self._target_time is not None:
            dt = float(time_s) - self._target_time
            if 1e-4 < dt < 0.20:
                raw = (v_t - self._target_velocity_prev) / dt
                # 死区：匀速目标（本次多数工况）反推出的加速度应在 0 附近抖动，
                # 2 m/s² 以下不采信，避免把数值噪声喂给 APN/MPC/ZEM/SMG。
                if np.all(np.isfinite(raw)) and 2.0 < norm(raw) <= 50.0:
                    self.target_acceleration = 0.85 * self.target_acceleration + 0.15 * raw
                elif np.all(np.isfinite(raw)) and norm(raw) <= 2.0:
                    self.target_acceleration = self.target_acceleration * 0.9
        self._target_velocity_prev = v_t.copy()
        self._target_time = float(time_s)
        self.target_velocity = v_t
        a_m = np.asarray(
            (
                getattr(estimator, "last_accel_world", None)
                if getattr(estimator, "last_accel_world", None) is not None
                else self.cfg["gravity_world_mps2"]
            ),
            dtype=float,
        )
        a_prev = np.asarray(
            (
                previous_accel
                if previous_accel is not None
                else getattr(self, "_decision_prev_accel", np.zeros(3))
            ),
            dtype=float,
        )
        a_free = a_m - a_prev
        a_rel = np.asarray(self.target_acceleration, dtype=float) - a_free
        t_go = _closest_approach_time(los * distance, v_rel, a_rel)
        zem = los * distance + v_rel * t_go + 0.5 * a_rel * t_go * t_go
        return {
            "r": los * distance,
            "los": los,
            "distance": distance,
            "v_m": v_m,
            "speed": speed,
            "vhat": unit(v_m) if speed > 1e-9 else np.array([1.0, 0.0, 0.0]),
            "closing": closing,
            "v_rel": v_rel,
            "v_t": v_t,
            "a_t": np.asarray(self.target_acceleration, dtype=float),
            "t_go": clamp(t_go, 0.05, 3.0),
            "gravity": np.asarray(self.cfg["gravity_world_mps2"], dtype=float),
            # 飞镖当前世界系加速度（含重力与气动），供"最小修正"律预测零控弹道
            "a_m": a_m,
            "a_prev": a_prev,
            "a_free": a_free,
            "zem": zem,
            "terminal_accel": 2.0 * zem / max(t_go * t_go, 1e-6),
        }

    def _law(self, st):
        algo = self.algorithm
        cfg = self.cfg
        gravity = st["gravity"]
        if algo == "ensemble":
            return self._ensemble_accel(st)
        if algo == "neuro":
            return self._neuro_accel(st)
        if algo == "los":
            # v4.0 基准：上游无对应律，保持"视线方向比例控制"，不补重力
            return 20.0 * proj(st["los"], st["vhat"])
        if algo == "pure_pursuit":  # v3.1
            gain = clamp(
                max(float(cfg["pure_pursuit_gain"]), 2.0 * st["speed"] / max(st["distance"], 0.5)),
                float(cfg["pure_pursuit_gain"]),
                float(cfg.get("pure_pursuit_max_gain", 4.0)),
            )
            pursuit = proj(st["los"], st["vhat"]) * (gain * st["speed"])
            # v4.1 的飞镖飞行时间足够长，纯追踪只追瞬时视线会把重力造成的
            # 末段高度误差留给最后几拍，随后出现明显过冲。补偿速度法向的重力
            # 分量，仍然只使用 IMU/模型重力先验，不读取目标真值。
            gravity_gain = float(cfg.get("pure_pursuit_gravity_comp_gain", 1.0))
            gravity_normal = proj(-gravity, st["vhat"])
            return pursuit + gravity_gain * gravity_normal
        if algo == "lead_pursuit":  # v3.2
            r_xy = np.array([st["r"][0], st["r"][1], 0.0])
            vt_xy = np.array([st["v_t"][0], st["v_t"][1], 0.0])
            speed_xy = math.hypot(st["v_m"][0], st["v_m"][1])
            t_int = _intercept_time(r_xy, vt_xy, speed_xy)
            aim_rel = st["r"] + st["v_t"] * t_int - 0.5 * gravity * t_int * t_int
            turn = float(cfg["pure_pursuit_gain"]) * max(1.0, 1.5 / max(t_int, 0.18))
            pp_gain = clamp(
                max(float(cfg["pure_pursuit_gain"]), 2.0 * st["speed"] / max(st["distance"], 0.5)),
                float(cfg["pure_pursuit_gain"]),
                float(cfg.get("pure_pursuit_max_gain", 4.0)),
            )
            pp = proj(st["los"], st["vhat"]) * (pp_gain * st["speed"])
            pp += float(cfg.get("pure_pursuit_gravity_comp_gain", 1.0)) * proj(-gravity, st["vhat"])
            lead = proj(unit(aim_rel), st["vhat"]) * (turn * st["speed"])
            target_speed = norm(st["v_t"])
            lead_weight = clamp(
                (target_speed - float(cfg.get("lead_pp_deadband_mps", 1.5)))
                / max(
                    float(cfg.get("lead_pp_full_mps", 2.5))
                    - float(cfg.get("lead_pp_deadband_mps", 1.5)),
                    1e-6,
                ),
                0.0,
                float(cfg.get("lead_max_weight", 0.25)),
            )
            return (1.0 - lead_weight) * pp + lead_weight * lead
        if algo == "pn":  # v3.3
            if st["closing"] <= 0.0:
                return np.zeros(3)
            pn = _pn_acceleration(
                st["r"], st["v_rel"], st["vhat"], st["closing"], float(cfg["navigation_constant"])
            )
            return proj(pn - gravity, st["vhat"])
        if algo == "apn":  # v3.4
            if st["closing"] <= 0.0:
                return np.zeros(3)
            pn = _pn_acceleration(
                st["r"], st["v_rel"], st["vhat"], st["closing"], float(cfg["navigation_constant"])
            )
            a_t_normal = proj(st["a_t"], st["vhat"])
            accel_gain = clamp(
                (norm(st["v_t"]) - float(cfg.get("apn_accel_deadband_mps", 0.5)))
                / max(
                    float(cfg.get("apn_accel_full_mps", 1.5))
                    - float(cfg.get("apn_accel_deadband_mps", 0.5)),
                    1e-6,
                ),
                0.0,
                1.0,
            )
            accel = pn + a_t_normal * (
                0.5
                * float(cfg["navigation_constant"])
                * accel_gain
                * float(cfg.get("apn_target_accel_gain", 0.0))
            )
            return proj(accel - gravity, st["vhat"])
        if algo == "zem":  # v3.5
            t_go = st["t_go"]
            rel_acc = st["a_t"] - st["a_free"]
            zem = st["r"] + st["v_rel"] * t_go + rel_acc * (0.5 * t_go * t_go)
            zem_normal = proj(zem, st["vhat"])
            return proj(zem_normal * (2.0 / max(t_go * t_go, 1e-6)), st["vhat"])
        if algo == "mpc":  # v3.6
            t_go = st["t_go"]
            k0, k1, kd = _mpc_gains(t_go, cfg)
            r_normal = proj(st["r"], st["vhat"])
            v_normal = proj(st["v_rel"], st["vhat"])
            d_normal = proj(st["a_t"] - st["a_free"], st["vhat"])
            return proj(-(k0 * r_normal + k1 * v_normal + kd * d_normal), st["vhat"])
        if algo == "smg":  # v3.7
            if st["closing"] <= 0.0:
                return np.zeros(3)
            # 上游在"靶只沿 Y 横移且接近轨道边界"时会把瞄准点预测到折返点；那需要靶的绝对 Y 与边界，
            # 纯视觉拿不到，这里退化为直接用当前视线（固定靶/常规移动靶下与上游一致）。
            s = proj(st["v_rel"], st["los"])
            boundary = max(1e-6, float(cfg["sliding_boundary_mps"]))
            switching = s * (1.0 / max(norm(s), boundary))
            rel_free = st["a_t"] - gravity
            u = (
                proj(rel_free, st["los"])
                + s * (st["closing"] / st["distance"] + float(cfg["sliding_lambda"]))
                + switching * float(cfg["sliding_gain"])
            )
            alignment = dot(st["los"], st["vhat"])
            if alignment > 0.2:
                accel = u - st["los"] * (dot(u, st["vhat"]) / alignment)
            else:
                accel = proj(u, st["vhat"])
            return proj(accel, st["vhat"])
        if algo == "minimal":
            # 最小修正：先算"完全不控"（只靠重力+气动）会不会脱靶；不脱靶就一个力都不给。
            # 预测里含飞镖当前实测加速度 a_m（已扣掉自身的上一条指令），
            # 所以重力带来的自然转弯算在内，不会像 PN/SMG 那样重复修正。
            t = float(st["t_go"])
            a_free = st["a_m"] - st["a_prev"]
            a_rel = -a_free  # 目标按惯性处理
            zem = st["r"] + st["v_rel"] * t + 0.5 * a_rel * t * t
            zem_perp = zem - dot(zem, st["los"]) * st["los"]
            miss = norm(zem_perp)
            self.last_zem_m = float(miss)
            if miss <= float(cfg["minimal_miss_tolerance_m"]) or t < float(
                cfg["minimal_min_tgo_s"]
            ):
                return np.zeros(3)
            # r = 目标 - 飞镖；施加 a 后相对位置变化 -0.5*a*t^2，故 a = +2*ZEM/t^2
            accel = 2.0 * zem_perp / (t * t)
            cap = float(cfg["minimal_max_accel_mps2"])
            if norm(accel) > cap > 0.0:
                accel = accel * (cap / norm(accel))
            return accel
        raise AssertionError(algo)

    def law_stack(self, st):
        """按固定顺序返回七个基础律的世界系加速度（7×3），供权重反求使用。"""
        return np.asarray([self._law_as(name, st) for name in ENSEMBLE_BASE], dtype=float)

    def _law_as(self, name, st):
        """用指定基础律求一次加速度，不改变本控制器的固定算法。"""
        saved = self.algorithm
        try:
            self.algorithm = name
            return np.asarray(self._law(st), dtype=float)
        finally:
            self.algorithm = saved

    def _ensemble_accel(self, st, update=True):
        """v4.8：七律加权综合 + 最小干预门控。

        权重只在"必须用力"时决定方向与配比；实际用量由预测脱靶缺口缩放，
        缺口小于死区就完全不干预，因此平均力与轨迹偏离都尽量小。
        update=False 时只求值、不推进门控平滑状态（供 v4.9 影子专家使用）。
        """
        weights = self.cfg.get("ensemble_weights") or {}
        total = np.zeros(3)
        weight_sum = 0.0
        for name in ENSEMBLE_BASE:
            try:
                weight = float(weights.get(name, 0.0))
            except (TypeError, ValueError):
                weight = 0.0
            if weight <= 0.0:
                continue
            candidate = self._law_as(name, st)
            if not np.all(np.isfinite(candidate)):
                continue
            total = total + weight * candidate
            weight_sum += weight
        if weight_sum <= 0.0:
            return np.zeros(3)
        return self._lazy_scale(st, total / weight_sum, update=update)

    def _lazy_scale(self, st, mixed, update=True, deadband=None, full=None):
        miss = norm(np.asarray(st["zem"], dtype=float))
        if deadband is None:
            deadband = max(0.0, float(self.cfg.get("lazy_deadband_m", 0.02)))
        if full is None:
            full = max(deadband + 1e-6, float(self.cfg.get("lazy_full_m", 0.15)))
        target = 0.0 if miss <= deadband else clamp((miss - deadband) / (full - deadband), 0.0, 1.0)
        previous = float(getattr(self, "_lazy_gain", 0.0))
        alpha = clamp(float(self.cfg.get("lazy_smoothing", 0.55)), 0.0, 1.0)
        gain = previous + alpha * (target - previous)
        if update:
            self._lazy_gain = gain
        return np.asarray(mixed, dtype=float) * gain

    def _load_neuro(self):
        if getattr(self, "_neuro", None) is not None:
            return self._neuro
        from pathlib import Path as _Path
        from neuro_policies import MODEL_DIR, load as _load_policy

        raw = str(self.cfg.get("neuro_policy_file", "neuro_policy.npz"))
        candidate = _Path(raw)
        path = candidate if candidate.is_absolute() else MODEL_DIR / raw
        try:
            reader = getattr(self, "_policy_reader", None)
            kind, params = reader(path, _load_policy) if reader is not None else _load_policy(path)
            policy = {"kind": kind, "params": params}
        except (OSError, ValueError, KeyError):
            policy = {}
        self._neuro = policy
        return policy

    def _neuro_forward(self, features, diagnostics=None):
        policy = self._load_neuro()
        if diagnostics is not None:
            diagnostics["forward_entered"] = True
            diagnostics["policy_kind"] = str(policy.get("kind")) if policy else None
        if not policy:
            return None
        from neuro_policies import predict as _predict

        if diagnostics is not None:
            diagnostics["predict_called"] = True
        action = _predict(policy["kind"], policy["params"], features, self._neuro_runtime_state)
        if diagnostics is not None:
            arr = np.asarray(action, dtype=float) if action is not None else None
            diagnostics["output_valid"] = bool(
                arr is not None and arr.shape == (6,) and np.all(np.isfinite(arr))
            )
        return action

    def neuro_features(self, observation, estimator, time_s, st, previous_accel=None):
        """v4.9 的策略输入：飞行时间 + IMU 估计状态 + 像素 + 预测脱靶。"""
        obs = observation or {}
        rotation = quat_to_matrix(estimator.q)
        los_rate_body = np.asarray(obs.get("los_rate_body", np.zeros(3)), dtype=float)
        los_rate_world = np.dot(rotation, los_rate_body)
        bearing = np.asarray(obs.get("bearing_body", (1.0, 0.0, 0.0)), dtype=float)
        pixel = obs.get("pixel") or (320.0, 240.0)
        size = obs.get("image_size") or (640.0, 480.0)
        velocity = np.asarray(estimator.velocity_world, dtype=float)
        zem = np.asarray(st["zem"], dtype=float)
        previous = np.asarray(
            (
                previous_accel
                if previous_accel is not None
                else getattr(self, "_decision_prev_accel", np.zeros(3))
            ),
            dtype=float,
        )
        features = np.concatenate(
            [
                [
                    float(time_s) / 2.0,
                    float(st["t_go"]) / 3.0,
                    float(st["speed"]) / 30.0,
                    float(st["distance"]) / 30.0,
                    float(st["closing"]) / 30.0,
                    norm(los_rate_world) / 2.0,
                ],
                bearing,
                los_rate_body / 2.0,
                velocity / 30.0,
                [
                    float(pixel[0]) / max(float(size[0]), 1.0),
                    float(pixel[1]) / max(float(size[1]), 1.0),
                ],
                zem,
                [norm(zem)],
                previous / 25.0,
            ]
        )
        if features.size != NEURO_FEATURE_DIM:
            raise ValueError(f"神经特征维度必须是 {NEURO_FEATURE_DIM}")
        return np.asarray(features, dtype=float)

    def _neuro_accel(self, st, diagnostics=None):
        obs = getattr(self, "_obs", None)
        est = getattr(self, "_est", None)
        now = getattr(self, "_now", 0.0)
        self._neuro_expert_full = False
        limit = float(self.cfg.get("max_accel_mps2", 25.0))
        if obs is None or est is None:
            self._neuro_expert_full = True
            if diagnostics is not None:
                diagnostics["expert_full"] = True
                diagnostics["blend"] = 1.0
                diagnostics["action_source"] = "expert_fallback_no_observation"
            return self._ensemble_accel(st)
        state_reset = self._neuro_last_time is None or not (
            0.08 <= now - self._neuro_last_time <= 0.12
        )
        if state_reset:
            self._neuro_runtime_state = {}
        self._neuro_last_time = now
        if diagnostics is not None:
            diagnostics["runtime_state_reset"] = bool(state_reset)
            diagnostics["runtime_state_source"] = "reset" if state_reset else "carried"
        moving_speed = norm(np.asarray(st["v_t"], dtype=float))
        threshold = max(1e-6, float(self.cfg.get("neuro_moving_speed_mps", 0.6)))
        if moving_speed > threshold:
            self._neuro_moving_latched = True
        # DAgger 影子专家：在"当前实际状态"上标注 v4.8 的动作，供事后重训练。
        expert_world = self._ensemble_accel(st, update=False)
        rotation = quat_to_matrix(est.q)
        self.last_shadow_action = np.clip(
            np.dot(rotation.T, expert_world) / max(limit, 1e-6), -1.0, 1.0
        )
        if diagnostics is not None:
            diagnostics["shadow_generated"] = True
        moving_blend = float(self.cfg.get("neuro_moving_blend", 0.5))
        if self._neuro_moving_latched and moving_blend >= 0.999:
            self._neuro_torque = np.zeros(3)
            self.last_network_raw = None
            self.last_policy_blend = 1.0
            self.last_action_source = "expert_moving_latched"
            self._neuro_expert_full = True
            if diagnostics is not None:
                diagnostics["expert_full"] = True
                diagnostics["blend"] = 1.0
                diagnostics["action_source"] = "expert_moving_latched"
                diagnostics["torque_fresh"] = True
            # 锁存后由综合控制器接管，并更新其内部状态。
            return self._ensemble_accel(st, update=True)
        # 影子专家按实际会执行的限幅裁剪，否则原始律在末段会远超 25 m/s²
        if self._feature_snapshot is None:
            self._feature_snapshot = self.neuro_features(
                obs, est, now, st, previous_accel=self._decision_prev_accel
            )
        action = self._neuro_forward(self._feature_snapshot, diagnostics)
        if action is None:
            if bool(self.cfg.get("neuro_require_policy", False)):
                raise RuntimeError("纯网络模式缺少策略权重，明确失败而不回退专家")
            self.last_network_raw = None
            self.last_policy_blend = 1.0
            self.last_action_source = "expert_fallback_no_policy"
            self._neuro_expert_full = True
            if diagnostics is not None:
                diagnostics["expert_full"] = True
                diagnostics["blend"] = 1.0
                diagnostics["action_source"] = "expert_fallback_no_policy"
            return self._ensemble_accel(st)
        self.last_network_raw = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        network_scale = float(self.cfg.get("neuro_network_scale", 1.0))
        # 输出死区：网络的小偏置会持续累积成弹道漂移，这里直接归零。
        body = np.asarray(action[:3], dtype=float) * network_scale
        torque = np.asarray(action[3:], dtype=float) * network_scale
        if norm(body) < float(self.cfg.get("neuro_force_deadband", 0.02)):
            body = np.zeros(3)
        if norm(torque) < float(self.cfg.get("neuro_torque_deadband", 0.10)):
            torque = np.zeros(3)
        # 与 v4.8 共用的最小干预门控：预测脱靶已在死区内就强制零输出，
        # 避免网络小偏置在长平飞段累积成几厘米的弹道漂移。
        base_blend = clamp(float(self.cfg.get("neuro_expert_blend", 0.0)), 0.0, 1.0)
        if now < float(self.cfg.get("neuro_startup_expert_s", 0.30)):
            base_blend = 1.0
        blend = base_blend
        # 目标运动时按锁存状态引入专家先验。
        moving_gain = (
            1.0
            if self._neuro_moving_latched
            else clamp((moving_speed - threshold) / threshold, 0.0, 1.0)
        )
        blend = max(blend, moving_gain * float(self.cfg.get("neuro_moving_blend", 0.5)))
        if blend > 0.0 and self.last_shadow_action is not None:
            body = (1.0 - blend) * body + blend * np.asarray(self.last_shadow_action, dtype=float)
        body = self._lazy_scale(
            st,
            body,
            update=True,
            deadband=float(self.cfg.get("neuro_lazy_deadband_m", 0.02)),
            full=float(self.cfg.get("neuro_lazy_full_m", 0.15)),
        )
        self._neuro_torque = torque * float(self.cfg.get("max_torque_nm", 0.004))
        self.last_policy_blend = float(blend)
        if blend <= 0.0:
            self.last_action_source = (
                "pure_network" if network_scale > 1e-9 else "network_removed_expert"
            )
        elif blend >= 0.999:
            self.last_action_source = "expert_only"
        else:
            self.last_action_source = "hybrid_network_expert"
        if diagnostics is not None:
            diagnostics["blend"] = float(blend)
            diagnostics["action_source"] = self.last_action_source
            diagnostics["expert_full"] = bool(self._neuro_expert_full)
            diagnostics["torque_fresh"] = True
        return np.dot(rotation, body * limit)

    def compute(
        self,
        observation,
        estimator,
        time_s,
        previous_world_accel=None,
        previous_valid=True,
        control_tick=None,
        frame_id=None,
        episode_frame=None,
        diagnostics=None,
    ):
        self._obs = observation
        self._est = estimator
        self._now = float(time_s)
        if diagnostics is not None:
            diagnostics["compute_called"] = True
            diagnostics["algorithm"] = self.algorithm
        self.last_control_tick = control_tick
        self.last_frame_id = frame_id
        self.last_episode_frame = episode_frame
        if previous_world_accel is None:
            prev_accel = np.asarray(getattr(self, "_last_accel_cmd", np.zeros(3)), dtype=float)
            prev_valid = bool(previous_valid) and hasattr(self, "_last_accel_cmd")
        else:
            prev_accel = np.asarray(previous_world_accel, dtype=float)
        self._decision_prev_accel = prev_accel.copy()
        self._decision_prev_valid = bool(previous_valid)
        st = self._world_state(observation, estimator, time_s, previous_accel=prev_accel)
        # 决策前唯一输入快照：推理、监督样本和诊断都复用它，动作提交前不得再计算一次。
        try:
            self._feature_snapshot = self.neuro_features(
                observation, estimator, time_s, st, previous_accel=prev_accel
            )
        except (ValueError, TypeError):
            self._feature_snapshot = None
        self.last_features = self._feature_snapshot
        if self._measured_launch_speed is None and st["speed"] > 0.5:
            self._measured_launch_speed = float(st["speed"])
        warmup = int(self.cfg.get("acquire_warmup_ticks", 0) or 0)
        age = getattr(estimator, "acquire_age", None)
        if (
            st["distance"] < 0.12
            or st["speed"] < 0.5
            or (warmup > 0 and age is not None and age < warmup)
        ):
            accel_world = np.zeros(3)
            if diagnostics is not None:
                diagnostics["law_skipped"] = True
                diagnostics["action_source"] = "law_skipped"
        else:
            measured_launch_speed = (
                self._measured_launch_speed
                if self._measured_launch_speed is not None
                else float(self.cfg.get("launch_speed_mps", 18.0))
            )
            if self.algorithm not in (
                "pure_pursuit",
                "los",
                "minimal",
                "ensemble",
                "neuro",
            ) and measured_launch_speed <= float(self.cfg.get("low_speed_pp_fallback_mps", 19.0)):
                gain = clamp(
                    max(
                        float(self.cfg["pure_pursuit_gain"]),
                        2.0 * st["speed"] / max(st["distance"], 0.5),
                    ),
                    float(self.cfg["pure_pursuit_gain"]),
                    float(self.cfg.get("pure_pursuit_max_gain", 8.0)),
                )
                accel_world = proj(st["los"], st["vhat"]) * (gain * st["speed"])
                accel_world += float(self.cfg.get("pure_pursuit_gravity_comp_gain", 1.0)) * proj(
                    -st["gravity"], st["vhat"]
                )
                if diagnostics is not None:
                    diagnostics["low_speed_pp_fallback"] = True
            else:
                if self.algorithm == "neuro":
                    accel_world = self._neuro_accel(st, diagnostics)
                else:
                    accel_world = self._law(st)
            if diagnostics is not None and self.algorithm != "neuro":
                diagnostics["action_source"] = "law_executed"
            terminal_blend_cfg = bool(self.cfg.get("ensemble_terminal_blend", False))
            terminal_applies = (
                self.algorithm not in ("pure_pursuit", "los", "minimal", "smg", "ensemble", "neuro")
                or (self.algorithm == "ensemble" and terminal_blend_cfg)
                or (self.algorithm == "neuro" and self._neuro_expert_full and terminal_blend_cfg)
            )
            if terminal_applies:
                start = float(self.cfg.get("terminal_blend_start_m", 6.0))
                full = float(self.cfg.get("terminal_blend_full_m", 2.5))
                weight = clamp((start - st["distance"]) / max(start - full, 1e-6), 0.0, 1.0)
                if weight > 0.0:
                    terminal = np.asarray(st["terminal_accel"], dtype=float)
                    if norm(st["zem"]) <= float(self.cfg.get("terminal_deadband_m", 0.02)):
                        terminal = np.zeros(3)
                    accel_world = (1.0 - weight) * accel_world + weight * terminal
        if bool(self.cfg.get("natural_guard_enable", True)) and self.algorithm not in (
            "los",
            "minimal",
        ):
            predicted_miss = norm(st["zem"])
            deadband = float(self.cfg.get("natural_guard_deadband_m", 0.12))
            full = float(self.cfg.get("natural_guard_full_m", 0.25))
            guard = clamp((predicted_miss - deadband) / max(full - deadband, 1e-6), 0.0, 1.0)
            accel_world = accel_world * guard
        limit = float(self.cfg["max_accel_mps2"])
        accel_norm = norm(accel_world)
        if accel_norm > limit > 0.0:
            accel_world = accel_world * (limit / accel_norm)
            accel_norm = limit
        elif limit <= 0.0:
            accel_world = np.zeros(3)
            accel_norm = 0.0
        self._last_accel_cmd = np.asarray(accel_world, dtype=float).copy()
        rotation = quat_to_matrix(estimator.q)
        mass = float(self.cfg["mass_kg_reference"])
        force = scale(np.dot(rotation.T, accel_world), mass)
        # 保视力矩：目标接近视场边缘时，用机体小力矩把机头轻轻带回，避免末段"看不见"。
        # 光轴固定就是机头 +X；边缘距离越小，力矩越大。这样不会在目标居中时持续扰动弹道。
        torque = np.zeros(3)
        torque_source = "zero"
        if bool(self.cfg.get("look_at_enable", False)):
            bearing = np.asarray(observation.get("bearing_body", (1.0, 0.0, 0.0)), dtype=float)
            if norm(bearing) > 1e-6:
                bearing = unit(bearing)
                angle_deg = math.degrees(math.acos(clamp(dot(bearing, X_AXIS), -1.0, 1.0)))
                deadband = float(self.cfg.get("look_at_deadband_deg", 28.0))
                angle_factor = clamp((angle_deg - deadband) / max(90.0 - deadband, 1.0), 0.0, 1.0)
                edge_factor = 0.0
                pixel = observation.get("pixel")
                image_size = observation.get("image_size", (640, 480))
                if pixel is not None and len(pixel) >= 2 and len(image_size) >= 2:
                    try:
                        u, v = float(pixel[0]), float(pixel[1])
                        width, height = float(image_size[0]), float(image_size[1])
                        edge_px = min(u, v, width - 1.0 - u, height - 1.0 - v)
                        margin = max(1.0, float(self.cfg.get("look_at_edge_margin_px", 48.0)))
                        edge_factor = clamp((margin - edge_px) / margin, 0.0, 1.0)
                    except (TypeError, ValueError):
                        edge_factor = 0.0
                activation = max(angle_factor, edge_factor)
                if activation > 0.0:
                    omega = np.asarray(getattr(estimator, "last_omega", np.zeros(3)), dtype=float)
                    torque = (
                        float(self.cfg.get("look_at_gain", 0.004))
                        * activation
                        * cross(X_AXIS, bearing)
                        - float(self.cfg.get("look_at_damping", 0.002)) * activation * omega
                    )
                    limit_tau = float(self.cfg.get("max_torque_nm", 0.004))
                    n_tau = norm(torque)
                    if n_tau > limit_tau > 0.0:
                        torque = torque * (limit_tau / n_tau)
                    torque_source = "look_at"
        # v4.9：神经网络自己给出力矩（机体系），不用保视环
        if self.algorithm == "neuro" and self._neuro_torque is not None:
            torque = np.asarray(self._neuro_torque, dtype=float)
            limit_tau = float(self.cfg.get("max_torque_nm", 0.004))
            n_tau = norm(torque)
            if n_tau > limit_tau > 0.0:
                torque = torque * (limit_tau / n_tau)
            torque_source = "network"
        wrench = (
            float(force[0]),
            float(force[1]),
            float(force[2]),
            float(torque[0]),
            float(torque[1]),
            float(torque[2]),
        )
        if diagnostics is not None:
            diagnostics["torque_source"] = torque_source
            if torque_source == "network" and diagnostics.get("torque_fresh") is not True:
                diagnostics["torque_fresh"] = False
        # 诊断记录复用决策前快照，绝不在动作提交后重算特征。
        self.last_features = self._feature_snapshot
        if bool(self.cfg.get("record_laws", False)):
            try:
                self.last_laws = self.law_stack(st)
            except (ValueError, TypeError):
                self.last_laws = None
        self.last_sent_world_accel = np.asarray(accel_world, dtype=float).copy()
        self.last_los_rate = np.asarray(observation["los_rate_body"], dtype=float).copy()
        self.last_time = float(time_s)
        diag = {
            "algorithm": self.algorithm,
            "range_est_m": st["distance"],
            "speed_est_mps": st["speed"],
            "closing_est_mps": st["closing"],
            "t_go_est_s": st["t_go"],
            "los_rate_rad_s": norm(np.asarray(observation["los_rate_body"], dtype=float)),
            "accel_command_mps2": accel_norm,
            "pixel": observation.get("pixel"),
            "bbox": observation.get("bbox"),
            "torque_command_nm": norm(torque),
        }
        return wrench, diag
