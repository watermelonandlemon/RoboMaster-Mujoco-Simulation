# -*- coding: utf-8 -*-
"""v4.2 视觉惯性前置追踪控制器。"""
import math
import numpy as np

# 相机光轴在飞行机体系就是机头 +X（CAMERA_TO_FLIGHT 把 (0,0,-1) 映射到 (1,0,0)）
X_AXIS = np.array([1.0, 0.0, 0.0])

ALGORITHMS = {
    "lead_pursuit": "前置追踪法（视觉惯性版）",
}
DEFAULTS = {
    # 视觉与执行器
    "max_accel_mps2": 25.0,
    "mass_kg_reference": 0.3,
    # 保视力矩环：目标接近图像边缘时才用小力矩把机头轻轻带回，避免相机先丢目标。
    # 力矩按边缘距离渐增，不在目标居中时持续拧动机体。
    "look_at_enable": False,
    "look_at_deadband_deg": 28.0,
    "look_at_edge_margin_px": 48.0,
    "look_at_gain": 0.004,
    "look_at_damping": 0.002,
    "max_torque_nm": 0.004,
    # 发射初值可以由配套仿真端的 IMU 首包更新。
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
    # 抗锁错：搜索窗口半宽（px）与距离一致性门限，见 vision_imu.py
    "roi_radius_px": 12.0,
    "min_area_px": 3,
    "range_gate_ratio": 0.30,
    "range_gate_closing_mps": 60.0,
    "gate_memory_s": 0.5,
    "acquire_warmup_ticks": 2,
    "terminal_blend_start_m": 8.0,
    "terminal_blend_full_m": 3.0,
    "terminal_deadband_m": 0.05,
    "natural_guard_enable": False,
    "natural_guard_deadband_m": 0.12,
    "natural_guard_full_m": 0.25,
    "low_speed_pp_fallback_mps": 19.0,
    "lead_pp_deadband_mps": 1.5,
    "lead_pp_full_mps": 2.5,
    "velocity_feedback_gain": 0.0,
    # ω 来源混合：0 = 纯滤波反推（cross(r,v)/r²），1 = 纯视线差分+陀螺补偿。
    "los_rate_blend": 0.0,
    "position_calibration_gain": 0.0,
    "pure_pursuit_gain": 2.0,
    "pure_pursuit_max_gain": 8.0,
    "lead_max_weight": 0.25,
    "pure_pursuit_gravity_comp_gain": 1.0,  # 抵消纯追踪几何转弯的重力分量
    "gravity_world_mps2": (0.0, 0.0, -9.81),
}
SNAPSHOT_DIM = 24
TICK_AUDIT_VERSION = "rm01-tick-audit-v1"
EPS = 1e-9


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


def _intercept_time(relative_position, target_velocity, missile_speed):
    """恒速假设下的时间估计。优先选取最早的正根。"""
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


class VisualGuidanceController:
    def __init__(self, algorithm, config=None):
        if algorithm not in ALGORITHMS:
            raise ValueError(f"unknown algorithm: {algorithm}")
        self.algorithm = algorithm
        self.cfg = {**DEFAULTS, **(config or {})}
        self.last_los_rate = None
        self.last_time = None
        self.target_velocity = np.zeros(3)
        self.target_acceleration = np.zeros(3)
        self._target_velocity_prev = None
        self._target_time = None
        self._last_accel_cmd = np.zeros(3)
        self._measured_launch_speed = None
        self.last_laws = None
        self.last_features = None
        self.last_sent_world_accel = np.zeros(3)
        self._feature_snapshot = None
        self._decision_prev_accel = np.zeros(3)
        self._decision_prev_valid = False

    def reset(self):
        self.last_los_rate = None
        self.last_time = None
        self.target_velocity = np.zeros(3)
        self.target_acceleration = np.zeros(3)
        self._target_velocity_prev = None
        self._target_time = None
        self._last_accel_cmd = np.zeros(3)
        self._measured_launch_speed = None
        self.last_laws = None
        self.last_features = None
        self.last_sent_world_accel = np.zeros(3)
        self._feature_snapshot = None
        self._decision_prev_accel = np.zeros(3)
        self._decision_prev_valid = False

    def _world_state(self, observation, estimator, time_s, previous_accel=None):
        """将视觉观测转换为世界坐标系下的相对运动状态。"""
        rotation = quat_to_matrix(estimator.q)
        los = unit(np.dot(rotation, np.asarray(observation["bearing_body"], dtype=float)))
        v_m = np.asarray(estimator.velocity_world, dtype=float)
        speed = norm(v_m)
        distance = max(float(observation["range_m"]), 1e-6)
        closing = -float(observation.get("range_rate_mps", 0.0))
        omega_world = np.dot(rotation, np.asarray(observation["los_rate_body"], dtype=float))
        v_rel = -closing * los + distance * cross(omega_world, los)
        v_t = v_m + v_rel
        # 用相邻观测的速度差估计目标加速度。
        # 仅在观测时间间隔正常时更新。忽略超过 50 m/s² 的跳变，以免
        # 观测中断、重新捕获或回合切换干扰估计。
        if self._target_velocity_prev is not None and self._target_time is not None:
            dt = float(time_s) - self._target_time
            if 1e-4 < dt < 0.20:
                raw = (v_t - self._target_velocity_prev) / dt
                # 目标匀速运动时，差分值可能因噪声在零附近波动。
                # 差分幅值不超过 2 m/s² 时，逐步衰减原估计。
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
            # 飞镖当前在世界坐标系中的加速度，包含重力和气动力。
            "a_m": a_m,
            "a_prev": a_prev,
            "a_free": a_free,
            "zem": zem,
            "terminal_accel": 2.0 * zem / max(t_go * t_go, 1e-6),
        }

    def _law(self, st):
        cfg = self.cfg
        gravity = st["gravity"]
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

    def law_stack(self, st):
        """记录前置追踪基础律的输出，实际发送值另见逐拍日志。"""
        return np.asarray([self._law(st)], dtype=float)

    def snapshot_features(self, observation, estimator, time_s, st, previous_accel=None):
        """保留传统版 24 列诊断字段，与本拍决策使用相同的输入快照。"""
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
        if features.size != SNAPSHOT_DIM:
            raise ValueError(f"诊断特征维度必须是 {SNAPSHOT_DIM}")
        return np.asarray(features, dtype=float)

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
        # 在提交动作前只生成一次诊断快照。
        try:
            self._feature_snapshot = self.snapshot_features(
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
            if measured_launch_speed <= float(self.cfg.get("low_speed_pp_fallback_mps", 19.0)):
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
                accel_world = self._law(st)
            if diagnostics is not None:
                diagnostics["action_source"] = "law_executed"
            start = float(self.cfg.get("terminal_blend_start_m", 6.0))
            full = float(self.cfg.get("terminal_blend_full_m", 2.5))
            weight = clamp((start - st["distance"]) / max(start - full, 1e-6), 0.0, 1.0)
            if weight > 0.0:
                terminal = np.asarray(st["terminal_accel"], dtype=float)
                if norm(st["zem"]) <= float(self.cfg.get("terminal_deadband_m", 0.02)):
                    terminal = np.zeros(3)
                accel_world = (1.0 - weight) * accel_world + weight * terminal
        if bool(self.cfg.get("natural_guard_enable", True)):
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
