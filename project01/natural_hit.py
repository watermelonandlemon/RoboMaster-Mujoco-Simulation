# -*- coding: utf-8 -*-
"""自然命中速度—俯仰角双向插值。"""
from __future__ import annotations

import json
import math
from pathlib import Path


def _lagrange(points, speed):
    total = 0.0
    for index, (x_i, y_i) in enumerate(points):
        term = y_i
        for other, (x_j, _) in enumerate(points):
            if other != index:
                term *= (speed - x_j) / (x_i - x_j)
        total += term
    return total


def _pchip_slopes(points):
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    h = [xs[i + 1] - xs[i] for i in range(len(xs) - 1)]
    delta = [(ys[i + 1] - ys[i]) / h[i] for i in range(len(h))]
    slopes = [0.0] * len(xs)
    slopes[0] = delta[0]
    slopes[-1] = delta[-1]
    for i in range(1, len(xs) - 1):
        if delta[i - 1] * delta[i] <= 0.0:
            slopes[i] = 0.0
        else:
            w1 = 2.0 * h[i] + h[i - 1]
            w2 = h[i] + 2.0 * h[i - 1]
            slopes[i] = (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i])
    return slopes


def _pchip(points, speed):
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    slopes = _pchip_slopes(points)
    index = next(i for i in range(len(xs) - 1) if xs[i] <= speed <= xs[i + 1])
    h = xs[index + 1] - xs[index]
    t = (speed - xs[index]) / h
    h00 = 2 * t ** 3 - 3 * t ** 2 + 1
    h10 = t ** 3 - 2 * t ** 2 + t
    h01 = -2 * t ** 3 + 3 * t ** 2
    h11 = t ** 3 - t ** 2
    return h00 * ys[index] + h10 * h * slopes[index] + h01 * ys[index + 1] + h11 * h * slopes[index + 1]


class NaturalHitTable:
    def __init__(self, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        self.points = sorted((float(speed), float(pitch)) for speed, pitch in data["points"])
        self.methods = {
            (float(row["left_speed_mps"]), float(row["right_speed_mps"])): row["method"]
            for row in data.get("interval_methods", [])
        }
        self.min_speed = self.points[0][0]
        self.max_speed = self.points[-1][0]
        self.min_pitch = min(pitch for _, pitch in self.points)
        self.max_pitch = max(pitch for _, pitch in self.points)

    def pitch_for_speed(self, speed):
        speed = float(speed)
        if speed < self.min_speed - 1e-9 or speed > self.max_speed + 1e-9:
            return None
        speed = max(self.min_speed, min(self.max_speed, speed))
        if abs(speed - self.min_speed) <= 1e-9:
            return self.points[0][1]
        if abs(speed - self.max_speed) <= 1e-9:
            return self.points[-1][1]
        index = next(i for i in range(len(self.points) - 1) if self.points[i][0] <= speed <= self.points[i + 1][0])
        left, right = self.points[index], self.points[index + 1]
        method = self.methods.get((left[0], right[0]), "linear")
        if method == "linear":
            return left[1] + (right[1] - left[1]) * (speed - left[0]) / (right[0] - left[0])
        if method == "quadratic":
            points = self.points[:3] if index == 0 else self.points[-3:] if index == len(self.points) - 2 else self.points[index - 1:index + 2]
            return _lagrange(points, speed)
        if method == "cubic":
            points = self.points[:4] if index == 0 else self.points[-4:] if index == len(self.points) - 2 else self.points[index - 1:index + 3]
            return _lagrange(points, speed)
        if method == "pchip":
            return _pchip(self.points, speed)
        raise ValueError(f"未知插值方法：{method}")

    def speed_for_pitch(self, pitch):
        pitch = float(pitch)
        if pitch < self.min_pitch - 1e-9 or pitch > self.max_pitch + 1e-9:
            return None
        low, high = self.min_speed, self.max_speed
        for _ in range(80):
            middle = (low + high) * 0.5
            if self.pitch_for_speed(middle) > pitch:
                low = middle
            else:
                high = middle
        return (low + high) * 0.5
