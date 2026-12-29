# -*- coding: utf-8 -*-
"""纯视觉 + IMU 观测。此模块不读取 MuJoCo 状态或视觉真值。"""
import math
import numpy as np

CAMERA_FOVY_DEG = 70.0
CAMERA_QUAT_STL = (0.0, math.sqrt(0.5), -math.sqrt(0.5), 0.0)
# STL -> flight body 固定校正：Ry(-90 deg)
STL_TO_FLIGHT = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)
# 相机 -> 飞行机体系 = inverse(STL->flight) * camera->STL
CAMERA_TO_FLIGHT = (0.5, 0.5, -0.5, -0.5)


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qnorm(q):
    n = math.sqrt(sum(float(x) * float(x) for x in q))
    if n < 1e-12:
        raise ValueError("invalid quaternion")
    return tuple(float(x) / n for x in q)


def qrot(q, v):
    w, x, y, z = qnorm(q)
    vx, vy, vz = map(float, v)
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def q_from_ypr(yaw_deg, pitch_deg, roll_deg):
    y, p, r = map(math.radians, (yaw_deg, pitch_deg, roll_deg))
    qz = (math.cos(y / 2), 0, 0, math.sin(y / 2))
    qy = (math.cos(-p / 2), 0, math.sin(-p / 2), 0)
    qx = (math.cos(r / 2), math.sin(r / 2), 0, 0)
    return qnorm(qmul(qmul(qz, qy), qx))


def q_integrate_body_rate(q, omega_body, dt):
    wx, wy, wz = map(float, omega_body)
    mag = math.sqrt(wx * wx + wy * wy + wz * wz)
    if mag * dt < 1e-12:
        return q
    half = 0.5 * mag * dt
    k = math.sin(half) / mag
    dq = (math.cos(half), wx * k, wy * k, wz * k)
    return qnorm(qmul(q, dq))


def unit(v):
    a = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(a))
    return a / n if n > 1e-12 else np.array([1.0, 0.0, 0.0])


def _green_components(mask, min_area=3):
    """4/8 邻域连通域标注（纯 NumPy/Python，等价 cv2.connectedComponents 的用途）。

    没有 OpenCV 时，原来的兜底把**所有**绿像素并成一个 bbox，窗口里只要有一点杂散绿
    就会把绿灯的框撑大、测距随之偏小。这里按连通域取最大者，与 OpenCV 路径口径一致。
    """
    height, width = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    ys, xs = np.nonzero(mask)
    components = []
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if visited[y0, x0]:
            continue
        stack = [(y0, x0)]
        visited[y0, x0] = True
        points = []
        while stack:
            y, x = stack.pop()
            points.append((y, x))
            for dy in (-1, 0, 1):
                ny = y + dy
                if ny < 0 or ny >= height:
                    continue
                for dx in (-1, 0, 1):
                    nx = x + dx
                    if nx < 0 or nx >= width:
                        continue
                    if mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        if len(points) < min_area:
            continue
        py = [p[0] for p in points]
        px = [p[1] for p in points]
        components.append(
            {
                "area": len(points),
                "x0": min(px),
                "y0": min(py),
                "x1": max(px),
                "y1": max(py),
                "points": points,
            }
        )
    return components


def detect_green_target(image_rgb, roi=None, min_area=3, *, trace=None):
    """返回绿灯连通域中心、包围盒和面积；找不到时返回 None。

    roi=(x0, y0, x1, y1) 为像素半开区间时只在该窗口内搜索。默认 None 即全画面。
    加窗口的原因：实测（v3.0 场地模型、dart_fpv 相机）场地网格里存在大量"过绿"像素，
    全画面搜索会让检测器锁到场地而不是绿灯——12 m 处场地有 17 个绿像素、绿灯只有 2 个，
    bbox 会从 2 px 变成 46 px，单目测距随之从 12 m 掉到 0.3 m。
    """
    if trace is not None:
        trace.update(backend_used="not_run", backend_reason=None)
    image = np.asarray(image_rgb)
    if image.ndim != 3 or image.shape[2] != 3:
        return None
    height, width = image.shape[:2]
    x_off = y_off = 0
    if roi is not None:
        x0, y0, x1, y1 = (int(round(v)) for v in roi)
        x_off = max(0, min(width - 1, x0))
        y_off = max(0, min(height - 1, y0))
        x_end = max(x_off + 1, min(width, x1))
        y_end = max(y_off + 1, min(height, y1))
        window = image[y_off:y_end, x_off:x_end]
    else:
        window = image
    if window.size == 0:
        return None
    rgb = window.astype(np.uint8, copy=False)
    r = rgb[:, :, 0].astype(np.int16)
    g = rgb[:, :, 1].astype(np.int16)
    b = rgb[:, :, 2].astype(np.int16)
    mask = (g > 65) & (g - r > 28) & (g - b > 22) & (g > r * 1.28) & (g > b * 1.18)
    try:
        import cv2

        m = mask.astype(np.uint8) * 255
        kernel = np.ones((3, 3), np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel)
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(m, 8)
        candidates = []
        for i in range(1, count):
            x, y, w, h, area = stats[i]
            if area >= 3 and w >= 2 and h >= 2:
                candidates.append(
                    (
                        int(area),
                        float(centroids[i][0]),
                        float(centroids[i][1]),
                        int(x),
                        int(y),
                        int(w),
                        int(h),
                    )
                )
        if candidates:
            a, u, v, x, y, w, h = max(candidates, key=lambda z: z[0])
            if trace is not None:
                trace.update(backend_used="opencv", backend_reason=None)
            return {"u": u + x_off, "v": v + y_off, "bbox": (x + x_off, y + y_off, w, h), "area": a}
        if trace is not None:
            trace.update(backend_used="numpy", backend_reason="opencv_no_candidate")
    except Exception as exc:
        if trace is not None:
            reason = (
                "opencv_unavailable"
                if isinstance(exc, ModuleNotFoundError) and exc.name == "cv2"
                else "opencv_error:" + type(exc).__name__
            )
            trace.update(backend_used="numpy", backend_reason=reason)
    ys, xs = np.nonzero(mask)
    if len(xs) < max(1, int(min_area)):
        return None
    # 无 OpenCV：按连通域取最大者（与 OpenCV 路径的遴选规则一致），再算加权质心。
    components = _green_components(mask, min_area=max(1, int(min_area)))
    if not components:
        return None
    if int(min_area) >= 3:
        # 默认口径：要求 2×2 以上的块，抑制场地杂散像素
        sized = [
            c for c in components if (c["x1"] - c["x0"] + 1) >= 2 and (c["y1"] - c["y0"] + 1) >= 2
        ]
        candidates = sized or components
    else:
        # 放宽口径（--min-area 1/2）：允许单像素目标，26 m 处的绿灯就是 1 px
        candidates = components
    best = max(candidates, key=lambda c: c["area"])
    weight_map = (g - np.maximum(r, b)).astype(float)
    pts = best["points"]
    weights = np.maximum(np.array([weight_map[p[0], p[1]] for p in pts], dtype=float), 1.0)
    u = float(np.average([p[1] for p in pts], weights=weights))
    v = float(np.average([p[0] for p in pts], weights=weights))
    x, y = best["x0"], best["y0"]
    w, h = best["x1"] - best["x0"] + 1, best["y1"] - best["y0"] + 1
    return {
        "u": u + x_off,
        "v": v + y_off,
        "bbox": (x + x_off, y + y_off, w, h),
        "area": int(best["area"]),
    }


class RelativeStateEKF:
    """相对状态滤波：状态 = [r(3), v_rel(3)]，世界系。

    预测用 IMU（飞镖加速度已知，目标按匀速建模）；在线量测只有相机和 IMU：
      * 视线方向（相机像素给出）
      * 绿灯连通域的像素尺寸（单目尺度的粗量测，带宽松噪声）
    像素尺寸不是仿真真值，也不读取靶座位置。它只作为低置信度的径向量测，
    让滤波器在飞行末段能及时收敛到真实靶板距离。
    输出给制导律的量（R、Ṙ、ω_los）都从滤波状态导出，比直接差分稳定得多。

    记号：r = p_target - p_missile，v_rel = v_target - v_missile
          ṙ = v_rel，v̇_rel = a_target - a_missile ≈ -a_measured
    """

    def __init__(self, cfg):
        self.cfg = dict(cfg or {})
        self.initialized = False
        self.r = np.zeros(3)
        self.v = np.zeros(3)
        self.P = np.eye(6)
        self.process_sigma = float(self.cfg.get("filter_process_sigma", 3.0))

    def reset(self):
        self.initialized = False
        self.r = np.zeros(3)
        self.v = np.zeros(3)
        self.P = np.eye(6)

    def initialize(self, r0, v0, sigma_r, sigma_v):
        self.r = np.asarray(r0, dtype=float).copy()
        self.v = np.asarray(v0, dtype=float).copy()
        self.P = np.diag([sigma_r**2] * 3 + [sigma_v**2] * 3)
        self.initialized = True

    def predict(self, dt, missile_acceleration_world):
        if not self.initialized or dt <= 0.0:
            return
        a = np.asarray(missile_acceleration_world, dtype=float)
        v_before = self.v
        self.r = self.r + v_before * dt - 0.5 * a * dt * dt
        self.v = v_before - a * dt
        F = np.eye(6)
        F[0:3, 3:6] = np.eye(3) * dt
        q = (self.process_sigma * dt) ** 2
        Q = np.diag([q * 0.25] * 3 + [q] * 3)
        self.P = F @ self.P @ F.T + Q

    def _transverse_basis(self):
        u = unit(self.r)
        helper = np.array([0.0, 0.0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        e1 = np.cross(u, helper)
        e1 = e1 / max(np.linalg.norm(e1), 1e-12)
        e2 = np.cross(u, e1)
        return u, np.stack([e1, e2], axis=1)

    def update_bearing(self, bearing_world, sigma_rad):
        """方向量测：只约束垂直于视线的两维，径向交给距离量测。"""
        if not self.initialized:
            return
        rho = max(float(np.linalg.norm(self.r)), 1e-6)
        u, B = self._transverse_basis()
        residual = B.T @ (np.asarray(bearing_world, dtype=float) * rho - self.r)
        H = np.zeros((2, 6))
        H[:, 0:3] = B.T
        Rm = np.eye(2) * (sigma_rad * rho) ** 2
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        delta = K @ residual
        self.r = self.r + delta[0:3]
        self.v = self.v + delta[3:6]
        self.P = (np.eye(6) - K @ H) @ self.P
        self.P = 0.5 * (self.P + self.P.T)

    def update_range(self, range_m, sigma_m):
        """用带噪声的单目尺度量测校正径向距离。"""
        if not self.initialized:
            return
        rho = max(float(np.linalg.norm(self.r)), 1e-6)
        u = self.r / rho
        H = np.zeros((1, 6))
        H[0, 0:3] = u
        residual = np.array([float(range_m) - rho])
        S = H @ self.P @ H.T + np.array([[sigma_m**2]])
        K = self.P @ H.T @ np.linalg.inv(S)
        delta = (K @ residual).reshape(-1)
        self.r = self.r + delta[0:3]
        self.v = self.v + delta[3:6]
        self.P = (np.eye(6) - K @ H) @ self.P
        self.P = 0.5 * (self.P + self.P.T)

    def state(self):
        rho = max(float(np.linalg.norm(self.r)), 1e-6)
        los = self.r / rho
        omega = np.cross(self.r, self.v) / (rho * rho)
        return {
            "range_m": rho,
            "los_world": los,
            "los_rate_world": omega,
            "range_rate_mps": float(np.dot(los, self.v)),
        }


def triangulate_sight_lines(points, directions):
    """用多条视线射线做最小二乘三角定位（视差测距）。

    每条射线给出"目标在 p_i + s*u_i 上"。对所有射线求同时满足的点 T：
        min_T Σ ||(I - u_i u_i^T)(T - p_i)||²
    正规方程 A T = b，其中 A = Σ(I - u_i u_i^T)、b = Σ(I - u_i u_i^T) p_i。

    只依赖**视线方向**（像素）与**自身位置**（IMU 航位推算），不需要距离量测，
    也不需要目标位置的先验。返回 (T, 残差rms_m, 基线m)；不可用时返回 None。

    可解性：射线近似平行（基线太短）时 A 接近奇异，此时结果不可信，直接拒绝。
    """
    if len(points) < 3:
        return None
    pts = np.asarray(points, dtype=float)
    dirs = np.asarray(directions, dtype=float)
    norms = np.linalg.norm(dirs, axis=1)
    if not np.all(np.isfinite(pts)) or not np.all(np.isfinite(dirs)) or np.any(norms < 1e-9):
        return None
    dirs = dirs / norms[:, None]
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for p, u in zip(pts, dirs):
        proj = np.eye(3) - np.outer(u, u)
        A += proj
        b += proj @ p
    # 条件数检查：最大/最小奇异值之比过大说明几何退化
    try:
        singular = np.linalg.svd(A, compute_uv=False)
    except np.linalg.LinAlgError:
        return None
    if singular[0] <= 1e-9 or singular[-1] / singular[0] < 1e-3:
        return None
    target = np.linalg.solve(A, b)
    residual = float(
        np.sqrt(
            np.mean(
                [
                    np.sum(((np.eye(3) - np.outer(u, u)) @ (target - p)) ** 2)
                    for p, u in zip(pts, dirs)
                ]
            )
        )
    )
    baseline = float(np.max(np.linalg.norm(pts - pts[0], axis=1)))
    return target, residual, baseline


class VisualInertialEstimator:
    """以已知发射初始条件初始化，之后仅积分 IMU；图像提供目标视线。"""

    def __init__(self, config):
        self.cfg = dict(config)
        yaw = float(config["launch_yaw_deg"])
        pitch = float(config["launch_pitch_deg"])
        roll = float(config.get("launch_roll_deg", 0.0))
        speed = float(config["launch_speed_mps"])
        self.q = q_from_ypr(yaw, pitch, roll)  # body -> world
        yr, pr = math.radians(yaw), math.radians(pitch)
        self.velocity_world = np.array(
            [
                speed * math.cos(pr) * math.cos(yr),
                speed * math.cos(pr) * math.sin(yr),
                speed * math.sin(pr),
            ],
            dtype=float,
        )
        self.last_imu_time = None
        self.last_bearing_body = None
        self.last_bearing_time = None
        self.los_rate_body = np.zeros(3)
        self.last_omega = np.zeros(3)
        self.last_target_range = None
        self.last_range_time = None
        self.range_rate_mps = 0.0
        self.last_bbox = None
        self.frame_count = 0
        # --- 抗锁错：搜索窗口 + 尺度一致性 ---
        # 实测（12~22 m）全画面搜索会锁到场地网格，bbox 从 2 px 变 46 px，距离从 12 m 掉到 0.3 m。
        self.roi_center_u = None  # None = 窗口居中于画面中线
        self.roi_radius_px = float(config.get("roi_radius_px", 12.0))
        self.gate_range_ratio = float(config.get("range_gate_ratio", 0.30))
        self.gate_closing_limit = float(config.get("range_gate_closing_mps", 60.0))
        self.gate_memory_s = float(config.get("gate_memory_s", 0.5))
        self.gate_range_m = None
        self.gate_time = None
        self.miss_count = 0
        # --- 相对状态滤波：把视线/距离/IMU 融成平滑的 R、Ṙ、ω_los ---
        self.use_filter = bool(config.get("use_relative_filter", True))
        self.filter = RelativeStateEKF(config)
        self.bearing_sigma_px = float(config.get("bearing_sigma_px", 1.0))
        self.last_accel_world = None
        # --- 唯一的世界系初值：发射位置；之后只用 IMU 航位推算 ---
        self.use_launch_position = bool(config.get("use_launch_position", True))
        self.launch_position_world = np.asarray(
            config.get("launch_position_world_m", (0.0, 0.0, 0.0)), dtype=float
        )
        self.position_world = (
            self.launch_position_world.copy() if self.use_launch_position else None
        )
        # 距离不由靶座世界坐标提供。滤波器用宽松的初始距离假设，随后只接受
        # 像素视线、像素尺度和 IMU 预测。像素尺度是噪声较大的传感器量测。
        self.initial_range_guess_m = float(config.get("initial_range_guess_m", 30.0))
        self.initial_range_sigma_m = float(config.get("initial_range_sigma_m", 15.0))
        self.initial_speed_sigma = float(config.get("initial_speed_sigma", 3.0))
        # 视差三角定位（方案 A）：用最近若干帧的"视线方向 + 自身位置"解出目标点。
        # 只用像素方位与 IMU 航位推算，不用距离量测、也不用靶位先验。
        # 视差三角定位实测：几何正确（基线 12 m、残差 1–16 mm），但命中率没有提升，
        # 因为修复初始化积分后状态估计已到毫米级，残差不在估计环节。默认关闭，留作对照实验。
        self.use_triangulation = bool(config.get("use_triangulation", False))
        self.triangulation_window_s = float(config.get("triangulation_window_s", 0.8))
        self.triangulation_min_baseline_m = float(config.get("triangulation_min_baseline_m", 0.8))
        self.triangulation_max_residual_m = float(config.get("triangulation_max_residual_m", 0.05))
        self._sight = []

    def reset_visual_track(self, full=False):
        self.last_bearing_body = None
        self.last_bearing_time = None
        self.last_target_range = None
        self.last_range_time = None
        self.range_rate_mps = 0.0
        self.los_rate_body = np.zeros(3)
        # 短丢靶后 EKF 仍在预测，重捕首帧必须直接恢复滤波闭合速度；
        # 否则 0.8*0+0.2*filtered 会把末段 closing 系统性压低约一个数量级。
        self._direct_range_rate_once = True
        if full:
            self.filter.reset()
            self.roi_center_u = None
            self.gate_range_m = None
            self.gate_time = None
            self.miss_count = 0

    def _roi(self, width, height):
        """返回像素半开区间 (x0, y0, x1, y1)；纵向保持全高（飞行中目标纵向位移大）。

        捕获阶段用固定窄带：不加宽、也不退回全画面——否则场地绿块会立刻把窗口撑开。
        只有**确认锁过一次之后**，才按连续丢失帧数逐步放宽，用来找回被风或机动带偏的目标。
        """
        center = self.roi_center_u if self.roi_center_u is not None else (width - 1) * 0.5
        radius = max(4.0, self.roi_radius_px)
        if self.gate_range_m is not None:
            radius *= 1.0 + min(self.miss_count, 8) / 4.0
        radius = min(radius, 0.5 * (width - 1))
        x0 = int(max(0, math.floor(center - radius)))
        x1 = int(min(width, math.ceil(center + radius) + 1))
        return (x0, 0, x1, height)

    def range_plausible(self, range_m, time_s):
        """尺度一致性否决：距离不能突变，隐含闭合速度不能超过物理上限。"""
        if self.gate_range_m is None or self.gate_time is None:
            return True
        if float(time_s) - self.gate_time > self.gate_memory_s:  # 记忆过期，重新捕获
            return True
        last = max(1e-3, float(self.gate_range_m))
        ratio = range_m / last
        if ratio < self.gate_range_ratio or ratio > 1.0 / self.gate_range_ratio:
            return False
        dt = float(time_s) - self.gate_time
        if dt > 1e-4 and (last - range_m) / dt > self.gate_closing_limit:
            return False
        return True

    def update_imu(self, packet):
        t = float(packet["time_s"])
        d = packet.get("data", {})
        omega = np.asarray(d.get("angular_velocity_body_rad_s", (0, 0, 0)), dtype=float)
        accel = np.asarray(d.get("acceleration_body_mps2", (0, 0, 0)), dtype=float)
        valid = bool(d.get("acceleration_valid", False))
        if (
            omega.shape != (3,)
            or accel.shape != (3,)
            or not np.all(np.isfinite(omega))
            or not np.all(np.isfinite(accel))
        ):
            raise ValueError("invalid IMU vector")
        if self.last_imu_time is not None:
            dt = t - self.last_imu_time
            if dt > 0 and dt <= 0.20:
                # 姿态先用陀螺仪积分；加速度包含重力，直接转世界系积分速度。
                self.q = q_integrate_body_rate(self.q, omega, dt)
                if valid:
                    a_world = np.asarray(qrot(self.q, accel), dtype=float)
                    velocity_before = self.velocity_world.copy()
                    self.velocity_world += a_world * dt
                    self.last_accel_world = a_world
                    if self.position_world is not None:
                        # 航位推算：梯形积分，比欧拉更贴近真值
                        self.position_world += 0.5 * (velocity_before + self.velocity_world) * dt
                    if self.use_filter:
                        # 相对状态预测：v̇_rel = a_target - a_missile ≈ -a_measured
                        self.filter.predict(dt, a_world)
                max_speed = float(self.cfg.get("max_estimated_speed_mps", 40.0))
                n = np.linalg.norm(self.velocity_world)
                if n > max_speed:
                    self.velocity_world *= max_speed / n
        elif valid and t > 1e-6 and t <= 0.20:
            # 第一个 IMU 包：把"发射 -> 第一个控制拍"这一段的 Δv 补上，
            # 否则整段飞行会带着一个恒定速度偏置（实测 0.33~0.68 m/s，
            # 直接造成约 1 m 的位置/距离误差）。这一段用首个加速度近似。
            a_world = np.asarray(qrot(self.q, accel), dtype=float)
            v_before = self.velocity_world.copy()
            self.velocity_world += a_world * t
            self.last_accel_world = a_world
            if self.position_world is not None:
                # 补上 [发射, 第一个控制拍] 的整段位移：v0*t + 0.5*a*t^2。
                # 只补 0.5*a*t^2 会漏掉 v0*t（约 0.6 m/拍），位置会带一个恒定偏移。
                self.position_world += v_before * t + 0.5 * a_world * t * t
            if self.use_filter:
                self.filter.predict(t, a_world)
        self.last_imu_time = t
        self.last_omega = omega
        return t

    def observe_pixel(self, u, v, time_s, width=640, height=480):
        """完美识别入口：外部直接给出绿灯的像素坐标，本函数只做状态估计。

        用途：按"假定识别准确、只使用像素坐标 + IMU"的设定，评估同一套制导律在
        "真值输入"与"像素输入"下的差异。
        与 observe_image 的区别：不做检测、不做门控，像素可信。
        """
        h, w = int(height), int(width)
        fy = (h * 0.5) / math.tan(math.radians(CAMERA_FOVY_DEG) * 0.5)
        cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
        ray_cam = unit(((float(u) - cx) / fy, (cy - float(v)) / fy, -1.0))
        bearing_led_body = unit(qrot(CAMERA_TO_FLIGHT, ray_cam))
        bearing_led_world = np.asarray(qrot(self.q, bearing_led_body), dtype=float)
        offset_world = np.asarray(
            self.cfg.get("green_to_collision_offset_world_m", (0, 0, 0)), dtype=float
        )

        # 距离未知。用宽松的初始范围启动相对滤波器，运行中只用像素视线和 IMU 预测。
        bearings_only = True

        if self.use_filter:
            sigma_rad = max(1e-3, self.bearing_sigma_px / max(fy, 1e-6))
            if not self.filter.initialized:
                rho0 = max(self.initial_range_guess_m, 1.0)
                self.filter.initialize(
                    bearing_led_world * rho0,
                    -np.asarray(self.velocity_world, dtype=float),
                    self.initial_range_sigma_m,
                    self.initial_speed_sigma,
                )
                self.acquire_age = 0
            else:
                self.filter.update_bearing(bearing_led_world, sigma_rad)
                self.acquire_age = getattr(self, "acquire_age", 0) + 1
            state = self.filter.state()
            triangulated = None
            if self.use_triangulation and self.position_world is not None:
                # 记录"当前视线 + 当前自身位置"；用最近若干帧的视差三角定位出目标点。
                # 只用像素方位与 IMU 航位推算，不用距离量测、也不用靶位先验。
                self._sight.append(
                    (
                        float(time_s),
                        np.asarray(self.position_world, dtype=float).copy(),
                        np.asarray(bearing_led_world, dtype=float).copy(),
                    )
                )
                horizon = float(time_s) - self.triangulation_window_s
                while self._sight and self._sight[0][0] < horizon:
                    self._sight.pop(0)
                if len(self._sight) >= 3:
                    solution = triangulate_sight_lines(
                        [item[1] for item in self._sight], [item[2] for item in self._sight]
                    )
                    if solution is not None:
                        point, residual, baseline = solution
                        if (
                            baseline >= self.triangulation_min_baseline_m
                            and residual <= self.triangulation_max_residual_m
                        ):
                            triangulated = point
                            self.last_triangulated_point = point.copy()
                            self.last_triangulation_quality = (residual, baseline)
            if triangulated is not None:
                r_aim = (triangulated + offset_world) - np.asarray(self.position_world, dtype=float)
                rho = max(float(np.linalg.norm(r_aim)), 1e-3)
                los_world = r_aim / rho
                velocity_rate = -np.asarray(self.velocity_world, dtype=float)
                omega_world = np.cross(r_aim, velocity_rate) / (rho * rho)
            else:
                r_aim = state["los_world"] * state["range_m"] + offset_world
                rho = max(float(np.linalg.norm(r_aim)), 1e-3)
                los_world = r_aim / rho
                velocity_rate = self.filter.v
                omega_world = np.cross(r_aim, velocity_rate) / (rho * rho)
            bearing_out = unit(qrot(qconj(self.q), los_world))
            los_rate_body = np.asarray(qrot(qconj(self.q), omega_world), dtype=float)
            range_rate = float(np.dot(los_world, velocity_rate))
        else:
            return None  # 纯方位观测必须有相对状态滤波器

        self.last_bearing_body = bearing_out
        self.last_bearing_time = float(time_s)
        self.last_target_range = rho
        self.last_range_time = float(time_s)
        self.los_rate_body = los_rate_body
        self.range_rate_mps = range_rate
        self.last_bbox = None
        self.frame_count += 1
        return {
            "bearing_body": bearing_out,
            "los_rate_body": los_rate_body.copy(),
            "range_m": rho,
            "range_rate_mps": range_rate,
            "range_rate_valid": True,
            "pixel": (float(u), float(v)),
            "bbox": (int(u), int(v), 0, 0),
            "image_size": (w, h),
        }

    def observe_image(self, image_rgb, time_s, *, trace=None):
        h, w = image_rgb.shape[:2]
        roi = self._roi(w, h)
        det = detect_green_target(
            image_rgb, roi=roi, min_area=int(self.cfg.get("min_area_px", 3)), trace=trace
        )
        if det is None:
            self.miss_count += 1
            self.last_bbox = None
            return None
        fy = (h * 0.5) / math.tan(math.radians(CAMERA_FOVY_DEG) * 0.5)
        fx = fy  # square pixels; vertical FOV is specified by MuJoCo fovy
        cx = (w - 1) * 0.5
        cy = (h - 1) * 0.5
        # MuJoCo camera: +X right, +Y up, looks along -Z.
        ray_cam = unit(((det["u"] - cx) / fx, (cy - det["v"]) / fy, -1.0))
        bearing_body = unit(qrot(CAMERA_TO_FLIGHT, ray_cam))
        # Axis-aligned green mesh extents measured from v3.0 move2_m03.
        # Project its known 3-D dimensions onto camera-up to account for pitch.
        sx, sy, sz = map(
            float, self.cfg.get("green_feature_size_world_m", (0.01988, 0.0570, 0.055184))
        )
        camera_up_world = np.asarray(qrot(self.q, (0.0, 0.0, 1.0)), dtype=float)
        feature_height = (
            sx * abs(camera_up_world[0])
            + sy * abs(camera_up_world[1])
            + sz * abs(camera_up_world[2])
        )
        pixel_height = max(1.0, float(det["bbox"][3]))
        feature_scale = float(self.cfg.get("green_feature_scale", 1.0))
        range_gate_m = fy * feature_height * feature_scale / pixel_height
        range_gate_m = float(np.clip(range_gate_m, 0.3, float(self.cfg.get("max_range_m", 100.0))))
        # Green LED centre and collision-box centre are distinct. Apply the
        # fixed CAD-derived offset as a geometric calibration prior, not live state.
        offset_world = np.asarray(
            self.cfg.get("green_to_collision_offset_world_m", (0, 0, 0)), dtype=float
        )
        offset_body = np.asarray(qrot(qconj(self.q), offset_world), dtype=float)
        aim_vector = range_gate_m * bearing_body + offset_body
        range_gate_m = max(0.3, float(np.linalg.norm(aim_vector)))
        bearing_body = unit(aim_vector)
        # 尺度一致性否决：距离突变或闭合速度超限 ⇒ 判定为锁错目标，本帧不输出观测。
        if not self.range_plausible(range_gate_m, time_s):
            self.last_bbox = None
            return None
        # 通过校验才更新搜索窗口与门限记忆。
        self.miss_count = 0
        self.roi_center_u = float(det["u"])
        self.gate_range_m = range_gate_m
        self.gate_time = float(time_s)
        # 观测必须经过相对状态滤波；不允许退回到“像素尺寸直接测距”。
        if not self.use_filter:
            self.last_bbox = None
            return None
        # ---- 观测重建 ----
        # 方向来自图像像素。绿灯尺寸只作为带宽松协方差的单目尺度量测，绝不把
        # 靶座世界坐标或仿真真值距离注入 EKF。距离和相对速度由初值、IMU、视线和尺度共同估计。
        raw_bearing_body = unit(qrot(CAMERA_TO_FLIGHT, ray_cam))
        bearing_led_world = np.asarray(qrot(self.q, raw_bearing_body), dtype=float)
        bearings_only = True
        filtered = None
        just_initialized = False
        if self.use_filter:
            sigma_rad = max(1e-3, self.bearing_sigma_px / max(fx, 1e-6))
            range_for_filter = max(self.initial_range_guess_m, 1.0)
            if not self.filter.initialized:
                r0 = bearing_led_world * max(range_for_filter, 0.05)
                v0 = -np.asarray(self.velocity_world, dtype=float)
                self.filter.initialize(r0, v0, self.initial_range_sigma_m, self.initial_speed_sigma)
                just_initialized = True
            else:
                just_initialized = False
                self.filter.update_bearing(bearing_led_world, sigma_rad)
            # 绿灯像素高度是实际可用的传感器信息，但远距离量化误差很大。
            # 用相对比例 + 绝对下限构造宽噪声，避免把 1~2 px 的读数当成精确测距。
            if bool(self.cfg.get("use_pixel_range_measurement", True)):
                sigma_ratio = max(0.0, float(self.cfg.get("pixel_range_sigma_ratio", 0.30)))
                sigma_floor = max(1e-3, float(self.cfg.get("pixel_range_sigma_floor_m", 0.20)))
                sigma_range = max(sigma_floor, sigma_ratio * range_gate_m)
                self.filter.update_range(range_gate_m, sigma_range)
            # 捕获后前几拍 ω 还在收敛，用计数让控制器晚一点给力（见 guidance.acquire_warmup_ticks）
            if just_initialized or not self.filter.initialized:
                self.acquire_age = 0
            else:
                self.acquire_age = getattr(self, "acquire_age", 0) + 1
            # 视觉反哺速度：v_m = v_target - v_rel（目标按匀速建模），用滤波估计纠正
            # 只靠 IMU 开环积分的速度会一直带着初值误差，进而让 ω 偏 20%、航位推算漂 1 m。
            gain = float(self.cfg.get("velocity_feedback_gain", 0.0) or 0.0)
            if gain > 0.0 and self.filter.initialized and not just_initialized:
                v_from_vision = -np.asarray(self.filter.v, dtype=float)
                speed_limit = float(self.cfg.get("max_estimated_speed_mps", 40.0))
                if (
                    np.all(np.isfinite(v_from_vision))
                    and np.linalg.norm(v_from_vision) < speed_limit
                ):
                    self.velocity_world = (1.0 - gain) * self.velocity_world + gain * v_from_vision
            state = self.filter.state()
            triangulated = None
            if self.use_triangulation and self.position_world is not None:
                # 记录"当前视线 + 当前自身位置"，用视差反解目标的 3D 点。
                self._sight.append(
                    (
                        float(time_s),
                        np.asarray(self.position_world, dtype=float).copy(),
                        np.asarray(bearing_led_world, dtype=float).copy(),
                    )
                )
                horizon = float(time_s) - self.triangulation_window_s
                while self._sight and self._sight[0][0] < horizon:
                    self._sight.pop(0)
                if len(self._sight) >= 3:
                    solution = triangulate_sight_lines(
                        [s[1] for s in self._sight], [s[2] for s in self._sight]
                    )
                    if solution is not None:
                        point, residual, baseline = solution
                        if (
                            baseline >= self.triangulation_min_baseline_m
                            and residual <= self.triangulation_max_residual_m
                        ):
                            triangulated = point
                            self.last_triangulated_point = point.copy()
                            self.last_triangulation_quality = (residual, baseline)
            if triangulated is not None:
                # 三角定位成功：目标点在世界上已知，相对位置与角速度直接算，
                # 不再依赖任何距离量测或靶位先验（只用了像素方位 + IMU 航位推算）。
                r_aim = (triangulated + offset_world) - np.asarray(self.position_world, dtype=float)
                rho = max(float(np.linalg.norm(r_aim)), 1e-3)
                los_world = r_aim / rho
                velocity_rate = -np.asarray(self.velocity_world, dtype=float)
                omega_world = np.cross(r_aim, velocity_rate) / (rho * rho)
            else:
                r_aim = state["los_world"] * state["range_m"] + offset_world
                rho = max(float(np.linalg.norm(r_aim)), 1e-3)
                los_world = r_aim / rho
                velocity_rate = self.filter.v
                omega_world = np.cross(r_aim, velocity_rate) / (rho * rho)
            filtered = {
                "bearing_body": unit(qrot(qconj(self.q), los_world)),
                "los_rate_body": np.asarray(qrot(qconj(self.q), omega_world), dtype=float),
                "range_m": rho,
                "range_rate_mps": float(np.dot(los_world, velocity_rate)),
            }
        # 首拍（或断档后重新捕获）直接采用滤波值，避免 EMA 从 0 起步把闭合速度压掉
        self._obs_seen = getattr(self, "_obs_seen", False)
        first_after_gap = (not self._obs_seen) or (
            time_s - getattr(self, "_last_obs_time", -1.0)
        ) > 0.15
        self._obs_seen = True
        self._last_obs_time = float(time_s)
        range_rate_valid = False
        if filtered is not None:
            bearing_body = filtered["bearing_body"]
            range_m = filtered["range_m"]
            self.los_rate_body = np.asarray(filtered["los_rate_body"], dtype=float)
            if (
                just_initialized
                or first_after_gap
                or getattr(self, "_direct_range_rate_once", False)
            ):
                self.range_rate_mps = float(filtered["range_rate_mps"])
                self._direct_range_rate_once = False
            else:
                self.range_rate_mps = 0.8 * self.range_rate_mps + 0.2 * filtered["range_rate_mps"]
            range_rate_valid = True
            # ω 的第二来源：视线差分 + 陀螺补偿。近碰撞航路上 cross(r,v)/r² 会把 v 的残差放大，
            # 而像素对"视线方向的变化率"是直接观测量。用 blend 混合两种来源。
            blend = float(self.cfg.get("los_rate_blend", 0.0) or 0.0)
            if (
                blend > 0.0
                and self.last_bearing_body is not None
                and self.last_bearing_time is not None
            ):
                dt_los = float(time_s) - self.last_bearing_time
                if 1e-4 < dt_los < 0.20:
                    db = (bearing_body - self.last_bearing_body) / dt_los
                    omega_diff = db + np.cross(self.last_omega, bearing_body)
                    omega_diff -= bearing_body * np.dot(bearing_body, omega_diff)
                    self.los_rate_body = (1.0 - min(blend, 1.0)) * self.los_rate_body + min(
                        blend, 1.0
                    ) * omega_diff
        else:
            if self.last_target_range is not None and self.last_range_time is not None:
                dr_dt = float(time_s) - self.last_range_time
                if 1e-4 < dr_dt < 0.20:
                    raw_rate = (range_m - self.last_target_range) / dr_dt
                    self.range_rate_mps = 0.55 * self.range_rate_mps + 0.45 * raw_rate
                    range_rate_valid = True
            if self.last_bearing_body is not None and self.last_bearing_time is not None:
                dt = float(time_s) - self.last_bearing_time
                if 1e-4 < dt < 0.20:
                    db = (bearing_body - self.last_bearing_body) / dt
                    # 视线惯性角速度在机体系表达：db/dt + omega_body x b。
                    self.los_rate_body = db + np.cross(self.last_omega, bearing_body)
                    # 去除径向分量，避免数值噪声污染角速度。
                    self.los_rate_body -= bearing_body * np.dot(bearing_body, self.los_rate_body)
        self.last_bearing_body = bearing_body
        self.last_bearing_time = float(time_s)
        self.last_target_range = range_m
        self.last_range_time = float(time_s)
        self.last_bbox = det["bbox"]
        self.frame_count += 1
        return {
            "bearing_body": bearing_body,
            "los_rate_body": self.los_rate_body.copy(),
            "range_m": range_m,
            "range_rate_mps": self.range_rate_mps,
            "range_rate_valid": range_rate_valid,
            "pixel": (det["u"], det["v"]),
            "bbox": det["bbox"],
            "area": det["area"],
            "image_size": (w, h),
            "velocity_world": self.velocity_world.copy(),
            "attitude_q": self.q,
        }
