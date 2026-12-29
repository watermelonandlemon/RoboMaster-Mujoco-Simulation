# -*- coding: utf-8 -*-
"""飞镖被动气动力模型（沿用早期版本的被动气动力计算）。

上游把气动做成**独立进程**：订阅 dart/state 算阻力，再往被动端口 18982 发。
v4.0 把它直接放进仿真端，于是 `python main.py` 一个进程就带上气动，
算法端不需要多跑一个进程，也不需要订阅真值。

与上游 `passive.py` 的差别只有一处：这里直接读 MuJoCo 的当前速度与姿态，
不经过网络与状态消息。力模型本身（常量、公式、符号）与上游逐行一致。

!! 上游文件头已注明：CDA_AXIAL / CDA_SIDE / CP_OFFSET_X 是联调占位值，
   不是经试验标定的真实气动参数。本文件照搬，不做"顺手调参"。
"""
from __future__ import annotations

import math

# ======================== 可调参数（与上游同值） ========================

AIR_DENSITY = 1.225      # 空气密度 kg/m^3，标准海平面近似值

CDA_AXIAL = 0.0010       # 沿飞镖纵轴（机体系 X）的等效阻力面积，m^2
CDA_SIDE = 0.0080        # 垂直纵轴（机体系 YZ）的等效阻力面积，m^2

CP_OFFSET_X = -0.08      # 压力中心相对质心沿机体 X 的位置，负值=尾部

_SQRT_HALF = math.sqrt(0.5)
# MuJoCo STL 本体坐标到飞行机体系的固定校正：STL 长轴 +Z，机体 +X 指向镖头。
_Q_STL_TO_FLIGHT = (_SQRT_HALF, 0.0, -_SQRT_HALF, 0.0)


# ======================== 四元数与坐标变换 ========================

def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_rotate(q, vector):
    w, x, y, z = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def world_velocity_to_flight_body(velocity_world, quaternion_stl):
    """世界系线速度 -> 飞行机体系（STL 四元数须右乘固定校正再逆旋转）。"""
    norm = math.sqrt(sum(float(v) ** 2 for v in quaternion_stl))
    if norm < 1e-12:
        raise ValueError("姿态四元数无效")
    q_stl = tuple(float(v) / norm for v in quaternion_stl)
    q_flight = quat_mul(q_stl, _Q_STL_TO_FLIGHT)
    q_norm = math.sqrt(sum(v * v for v in q_flight))
    q_flight = tuple(v / q_norm for v in q_flight)
    return quat_rotate(quat_conjugate(q_flight),
                       tuple(float(v) for v in velocity_world))


# ======================== 阻力与恢复力矩 ========================

def calculate_drag_force_body(velocity_world, quaternion_stl, rho=AIR_DENSITY,
                              cda_axial=CDA_AXIAL, cda_side=CDA_SIDE,
                              cp_offset_x=CP_OFFSET_X):
    """飞行机体系六维气动力 (fx,fy,fz,mx,my,mz)。

    纵向阻力沿机体 X；横向阻力作用于质心后方的压力中心，M = r x F，
    使机头趋向速度方向（风标效应）。
    """
    values = (tuple(float(v) for v in velocity_world)
              + tuple(float(v) for v in quaternion_stl))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("速度或姿态包含非有限数值")
    if rho < 0.0 or cda_axial < 0.0 or cda_side < 0.0:
        raise ValueError("空气密度和 CdA 参数不能为负数")
    if not math.isfinite(cp_offset_x) or cp_offset_x >= 0.0:
        raise ValueError("CP_OFFSET_X 必须为负数，表示压力中心位于质心后方")

    vx, vy, vz = world_velocity_to_flight_body(velocity_world, quaternion_stl)

    fx = -0.5 * rho * cda_axial * abs(vx) * vx
    speed_side = math.hypot(vy, vz)
    fy = -0.5 * rho * cda_side * speed_side * vy
    fz = -0.5 * rho * cda_side * speed_side * vz

    mx = 0.0
    my = -cp_offset_x * fz
    mz = cp_offset_x * fy
    return (fx, fy, fz, mx, my, mz)
