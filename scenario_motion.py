# -*- coding: utf-8 -*-
"""场景协议使用的确定性靶标运动模型。

与 mujoco_sim.TargetMotionPlan 的运动学一致，但参数完全由场景清单显式给出，
不依赖仿真端内部随机数抽取，因而可以按清单重放并生成内容指纹。
"""
from __future__ import annotations

import random

TARGET_MIN_OFFSET_MM = -280.0
TARGET_MAX_OFFSET_MM = 280.0
DIRECTION_INTERVAL_S = 0.4
SUPPORTED_MODES = ("fixed", "random_fixed", "early_moving", "late_moving", "sustained_moving")


class ScenarioTargetMotion:
    def __init__(self, mode, initial_offset_mm=0.0, speed_mps=0.0, direction=1,
                 start_time=0.0, stop_time=0.0, change_seed=0):
        if mode not in SUPPORTED_MODES:
            raise ValueError(f"不支持的场景靶标模式：{mode}")
        self.mode = mode
        self.offset_mm = float(initial_offset_mm)
        self.speed_mps = float(speed_mps)
        self.direction = int(direction if direction in (-1, 1) else 1)
        self.start_time = float(start_time)
        self.stop_time = float(stop_time)
        self.next_change_time = self.start_time + DIRECTION_INTERVAL_S
        self.last_time = 0.0
        self.rng = random.Random(int(change_seed))

    def _move_for(self, duration):
        if duration <= 0:
            return
        candidate = self.offset_mm + self.direction * self.speed_mps * 1000.0 * duration
        low, high = TARGET_MIN_OFFSET_MM, TARGET_MAX_OFFSET_MM
        while candidate > high or candidate < low:
            if candidate > high:
                candidate = 2.0 * high - candidate
                self.direction = -1
            elif candidate < low:
                candidate = 2.0 * low - candidate
                self.direction = 1
        self.offset_mm = max(low, min(high, candidate))
        if abs(self.offset_mm - high) < 1e-9 and self.direction > 0:
            self.direction = -1
        elif abs(self.offset_mm - low) < 1e-9 and self.direction < 0:
            self.direction = 1

    def advance_to(self, sim_time):
        sim_time = float(sim_time)
        if sim_time + 1e-10 < self.last_time:
            raise ValueError("仿真时间回退后应重新创建 ScenarioTargetMotion")
        if self.stop_time > self.start_time:
            left = max(self.last_time, self.start_time)
            right = min(sim_time, self.stop_time)
            while right - left > 1e-10:
                end = min(right, self.next_change_time)
                if end > left:
                    self._move_for(end - left)
                    left = end
                if left >= self.next_change_time - 1e-10:
                    if left < self.stop_time - 1e-10:
                        self.direction = self.rng.choice((self.direction, -self.direction))
                    self.next_change_time += DIRECTION_INTERVAL_S
        self.last_time = max(self.last_time, sim_time)
        return self.offset_mm


def sample_fingerprint(mode, initial_offset_mm, speed_mps, direction, start_time, stop_time,
                       change_seed, horizon_s=2.1, dt_s=0.02):
    """在固定仿真时刻轴上采样完整规划时域的位移，用于内容指纹与去重。"""
    motion = ScenarioTargetMotion(mode, initial_offset_mm, speed_mps, direction,
                                  start_time, stop_time, change_seed)
    samples = []
    steps = int(round(horizon_s / dt_s))
    for index in range(steps + 1):
        samples.append(round(motion.advance_to(index * dt_s), 6))
    return samples
