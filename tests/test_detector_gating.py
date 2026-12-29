"""合成图像与观测更新测试，覆盖窗口选择、距离一致性和跟踪重置。"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from guidance import DEFAULTS  # noqa: E402
from vision_imu import VisualInertialEstimator, detect_green_target  # noqa: E402


def _canvas(width=320, height=240):
    return np.zeros((height, width, 3), dtype=np.uint8)


def test_roi_ignores_green_outside_window():
    image = _canvas()
    image[150:170, 30:45] = [5, 200, 5]    # 场地式大绿块（窗口外）
    image[206:212, 156:162] = [5, 200, 5]  # 中心小绿灯（窗口内）
    full = detect_green_target(image)
    assert full is not None and full["bbox"][2] > 10, "全幅检测应覆盖较大的绿色区域"
    windowed = detect_green_target(image, roi=(150, 0, 172, 240))
    assert windowed is not None, "窗口内应有检出"
    assert 155 <= windowed["u"] <= 163, windowed["u"]
    assert windowed["bbox"][2] <= 8, windowed["bbox"]
    assert windowed["area"] <= 40, windowed["area"]


def test_roi_returns_none_when_window_is_empty():
    image = _canvas()
    image[150:170, 30:45] = [5, 200, 5]
    assert detect_green_target(image, roi=(150, 0, 172, 240)) is None


def test_distance_jump_is_rejected():
    estimator = VisualInertialEstimator(dict(DEFAULTS))
    estimator.gate_range_m = 5.0
    estimator.gate_time = 1.00
    assert estimator.range_plausible(4.8, 1.05) is True      # 正常逼近
    assert estimator.range_plausible(0.3, 1.05) is False     # 掉到 6%，锁错
    assert estimator.range_plausible(40.0, 1.05) is False    # 跳远 8 倍
    assert estimator.range_plausible(0.3, 1.60) is True      # 记忆过期后允许重捕获


def test_closing_speed_limit_rejects_teleport():
    estimator = VisualInertialEstimator(dict(DEFAULTS))
    estimator.gate_range_m = 6.0
    estimator.gate_time = 1.00
    # 0.03 s 内从 6 m 变 4.8 m ⇒ 40 m/s，允许；变成 3.0 m ⇒ 100 m/s，拒绝
    assert estimator.range_plausible(4.8, 1.03) is True
    assert estimator.range_plausible(3.0, 1.03) is False


def test_estimator_does_not_lock_onto_field_clutter():
    """场地大绿块 + 中心小绿灯：不应输出大 bbox / 假近距离。"""
    estimator = VisualInertialEstimator(dict(DEFAULTS))
    image = _canvas()
    image[140:190, 20:80] = [8, 190, 8]     # 场地：面积 3000 px，中心 (50,165)
    image[206:212, 156:162] = [5, 200, 5]   # 绿灯：6x6 px，中心 (159,209)
    observation = estimator.observe_image(image, 0.0)
    assert observation is not None, "窗口内应检出绿灯"
    assert observation["pixel"][0] < 175, observation["pixel"]
    assert observation["bbox"][2] <= 10, observation["bbox"]
    # 6 px 高的绿灯按公式约 1.8 m，不可能是场地大块反推出的 0.3 m
    assert observation["range_m"] > 1.0, observation["range_m"]


def test_roi_follows_confirmed_detection():
    estimator = VisualInertialEstimator(dict(DEFAULTS))
    estimator.roi_center_u = 240.0
    x0, y0, x1, y1 = estimator._roi(320, 240)
    assert x0 <= 240 <= x1 - 1
    assert x1 - x0 <= 2 * int(estimator.roi_radius_px) + 3
    assert (y0, y1) == (0, 240)


def test_reset_visual_track_keeps_gate_unless_full():
    estimator = VisualInertialEstimator(dict(DEFAULTS))
    estimator.gate_range_m = 5.0
    estimator.gate_time = 1.0
    estimator.roi_center_u = 200.0
    estimator.reset_visual_track()
    assert estimator.gate_range_m == 5.0 and estimator.roi_center_u == 200.0
    assert estimator._direct_range_rate_once is True
    estimator.reset_visual_track(full=True)
    assert estimator.gate_range_m is None and estimator.roi_center_u is None


# ---------------- 相对状态滤波 ----------------
def test_filter_predict_moves_against_missile_acceleration():
    from vision_imu import RelativeStateEKF

    ekf = RelativeStateEKF({})
    ekf.initialize(np.array([-10.0, 0.0, 0.0]), np.array([15.0, 0.0, 0.0]), 1.0, 1.0)
    # 飞镖向 +X 加速：相对距离应缩短、相对速度应减去该加速度
    ekf.predict(0.1, np.array([5.0, 0.0, 0.0]))
    assert ekf.r[0] > -10.0 + 15.0 * 0.1 - 0.5 * 5.0 * 0.01 - 1e-6
    assert abs(ekf.v[0] - (15.0 - 0.5)) < 1e-6


def test_filter_bearing_update_pulls_toward_measurement():
    from vision_imu import RelativeStateEKF

    ekf = RelativeStateEKF({})
    ekf.initialize(np.array([-10.0, 1.0, 0.0]), np.array([15.0, 0.0, 0.0]), 1.0, 1.0)
    ekf.update_bearing(np.array([-1.0, 0.0, 0.0]), 0.005)
    # 量测说目标在正前方，横向分量应被拉小
    assert abs(ekf.r[1]) < 1.0


def test_filter_range_update_sets_magnitude():
    from vision_imu import RelativeStateEKF

    ekf = RelativeStateEKF({})
    ekf.initialize(np.array([-10.0, 0.0, 0.0]), np.array([15.0, 0.0, 0.0]), 1.0, 1.0)
    ekf.update_range(8.0, 0.1)
    assert abs(np.linalg.norm(ekf.r) - 8.0) < 1.0


def test_acquire_warmup_zeroes_command_right_after_acquisition():
    from guidance import VisualGuidanceController

    estimator = VisualInertialEstimator(dict(DEFAULTS))
    estimator.acquire_age = 1          # 捕获后第 1 拍，仍处于2拍预热
    controller = VisualGuidanceController("lead_pursuit", dict(DEFAULTS))
    observation = {
        "bearing_body": np.array([0.99, 0.05, 0.1]),
        "los_rate_body": np.array([0.0, 0.02, 0.0]),
        "range_m": 6.0, "range_rate_mps": -15.0, "range_rate_valid": True,
        "pixel": (160, 120), "bbox": (158, 118, 3, 3),
    }
    wrench, diag = controller.compute(observation, estimator, 1.0)
    assert diag["accel_command_mps2"] == 0.0
    assert all(abs(x) < 1e-12 for x in wrench)
