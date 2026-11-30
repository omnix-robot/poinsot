# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""几何小工具:旋转表示、轴线最小二乘交点、周期单峰函数选峰、SO(3) 对数、批量叉乘。"""
from __future__ import annotations

import math

import numpy as np


def rpy_to_R(r, p, y):
    """URDF 约定:R = Rz(y) · Ry(p) · Rx(r)。"""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def R_to_rpy(R):
    sp = -R[2, 0]
    if abs(sp) < 1 - 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), math.asin(sp), math.atan2(R[1, 0], R[0, 0])
    return 0.0, math.copysign(math.pi / 2, sp), math.atan2(-R[0, 1], R[1, 1])   # 万向锁


def base_R(rpy_deg):
    """安装角(滚转、俯仰、偏航,度)→ 旋转矩阵。约定:公共(逻辑)系向量 = base_Rᵀ · 物理基座系向量。"""
    return rpy_to_R(*[math.radians(v) for v in (rpy_deg or [0, 0, 0])])


def axis_rot(axis, angle):
    """绕单位轴 axis 转 angle 的 4×4 齐次变换(Rodrigues)。"""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K
    return T


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v * 0.0


def _unit_jac(v, dv):
    """d(v/|v|) = (I − uuᵀ) dv / |v|;dv 为 (3, n)。"""
    nv = np.linalg.norm(v)
    u = v / nv
    return (dv - np.outer(u, u @ dv)) / nv, u


def lsq_point(lines):
    """一组直线 (p, d)(d 为单位方向)的最小二乘交点、最大残差与 3×3 法矩阵条件数。
    解 [Σ(I − ddᵀ)] x = Σ(I − ddᵀ) p。"""
    A, b = np.zeros((3, 3)), np.zeros(3)
    for p, d in lines:
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ p
    c = np.linalg.lstsq(A, b, rcond=None)[0]
    res = max(np.linalg.norm((np.eye(3) - np.outer(d, d)) @ (c - p)) for p, d in lines)
    return c, res, float(np.linalg.cond(A))


def pick_peak(q0, lo, hi, f, tol=1e-9):
    """周期 2π 的单峰函数(峰在 q0 + 2πk)在限位 [lo, hi] 内的最大点。
    限位内有多个等价峰(跨度 > 2π,如连续关节 ±2π)时取离零位最近的,避免关节映射整圈偏移;
    舍入略越界的峰吸附到端点;限位内没有峰时最大值必在端点,取 f 较大的一端。"""
    two_pi = 2 * math.pi
    k0 = math.ceil((lo - q0) / two_pi)
    n = int(math.ceil((hi - lo) / two_pi)) + 1
    cands = [min(max(q0 + two_pi * k, lo), hi) for k in range(k0 - 1, k0 + n + 1)
             if lo - tol <= q0 + two_pi * k <= hi + tol]
    if cands:
        return min(cands, key=abs)
    return lo if f(lo) >= f(hi) else hi


def so3_log(R):
    """旋转矩阵 → 旋转向量(方向 = 转轴,长度 = 转角);θ≈0 与 θ≈π 单独处理。"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    c = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    th = math.acos(c)
    wx, wy, wz = R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]
    if th < 1e-6:
        return np.array([0.5 * wx, 0.5 * wy, 0.5 * wz])
    if th > math.pi - 1e-4:
        A = (R + np.eye(3)) * 0.5
        k = int(np.argmax(np.diag(A)))
        return unit(A[:, k]) * th
    f = th / (2.0 * math.sin(th))
    return np.array([f * wx, f * wy, f * wz])


_I1, _I2 = np.array([1, 2, 0]), np.array([2, 0, 1])


def cross_rows(A, b):
    """A (n,3) 每行 × b (3,) 或 (n,3)。"""
    if b.ndim == 1:
        return A[:, _I1] * b[_I2] - A[:, _I2] * b[_I1]
    return A[:, _I1] * b[:, _I2] - A[:, _I2] * b[:, _I1]
