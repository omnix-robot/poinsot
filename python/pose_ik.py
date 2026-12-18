# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""逆解 pose_ik:末端位姿优先 + 构型参考先验 + 每轴补偿量(盒约束 Levenberg–Marquardt,热启动,每拍一次)。

    优化目标  q* = argmin_q F(q)
    代价      F(q) = |(p_d − p(q))/L|² + |log(R_d R(q)ᵀ)|² + μ|W(q − q_ref)|²
    约束      max(q_lo, q_ref − b) ≤ q ≤ min(q_hi, q_ref + b)(空交集时取 clip(q_ref) 并锁定该轴)

- L:位置/姿态换算长度,按从臂伸直肩腕长度自动缩放(L_mu_for);μ 随 L 同步缩放。
- 先验很小:末端够得着时几乎不影响末端精度,只决定末端管不到的方向(冗余臂角、肘伸直点、腕奇异)。
- 速度/加速度限制不属于逆解,由执行层负责。
"""
from __future__ import annotations

import numpy as np

from .geometry import _unit_jac, cross_rows, so3_log, unit

# L = κ·ℓ(ℓ = 从臂伸直肩腕长度),κ 取自参考臂 ℓ = 0.5743 m 时 L = 0.14 m(= 位置 50 : 姿态 1 的权重比);
# 全从臂对比:固定 0.14 / 按臂长 / 运动学特征长度三种取法,7 轴臂各项差异在小数点后一两位。
L_KAPPA = 0.14 / 0.5743
MU_REF, L_REF = 3e-3, 0.14


def L_mu_for(reach_max, mu_ref=MU_REF):
    """从臂伸直肩腕长度 [m] → (L, μ);μ = μ_ref·(L_ref/L)² 保持先验相对位置项的强度。"""
    L = L_KAPPA * float(reach_max)
    return L, mu_ref * (L_REF / L) ** 2


def default_budget_deg(n, el):
    """默认每轴补偿量:肩肘 20°、腕 180°。"""
    return np.array([20.0] * (el + 1) + [180.0] * (n - el - 1))


def default_weights(n, el):
    """默认先验逐轴权重:肩肘 1、腕 0.5。"""
    return np.array([1.0] * (el + 1) + [0.5] * (n - el - 1))


def box_qp(H, g, lo, hi):
    """min ½xᵀHx − gᵀx,lo ≤ x ≤ hi(H 正定;小规模有效集,带乘子检查与释放;上下界重合的轴永久锁定)。"""
    n = g.size
    eq = hi - lo <= 1e-12
    if not eq.any():                                    # 快速通道:无约束解在界内
        x = np.linalg.solve(H, g)
        if np.all((x >= lo) & (x <= hi)):
            return x
    x = np.where(eq, lo, 0.0)
    fixed = eq.copy()
    for _ in range(3 * n):
        free = ~fixed
        Hf = H[free]
        x[free] = np.linalg.solve(Hf[:, free], g[free] - Hf[:, fixed] @ x[fixed])
        out = free & ((x < lo) | (x > hi))
        if out.any():                                   # 越界:钉到边界
            x[out] = np.clip(x[out], lo[out], hi[out])
            fixed |= out
            continue
        grad = H @ x - g                                # 钉住变量的乘子符号不对就释放(最大者)
        bad = fixed & ~eq & (((x <= lo) & (grad < -1e-12)) | ((x >= hi) & (grad > 1e-12)))
        if not bad.any():
            break
        fixed[np.argmax(np.where(bad, np.abs(grad), -1.0))] = False
    return x


def nullspace_prior(J, eps):
    """沿弱奇异方向给予较高代价，每次求解只计算一次。"""
    I = np.eye(J.shape[1])
    return np.linalg.solve(J.T @ J + eps**2 * I, eps**2 * I)


class PoseIK:
    """fk: q → (O, Z, tip, R, ...)(各关节原点、转轴、末端位置、末端姿态,基座系),例如 FastArm(model).fk。"""

    def __init__(self, fk, lower, upper, L=0.14, mu=3e-3, w_post=(1, 1, 1, 1, 0.5, 0.5, 0.5), budget=None, iters=8):
        self.fk = fk
        self.lower, self.upper = np.asarray(lower, float), np.asarray(upper, float)
        self.n = self.lower.size
        self.budget = None if budget is None else np.asarray(budget, float)   # 每轴最大补偿量 [rad]
        self.L, self.iters = L, iters
        self.P = mu * np.asarray(w_post, float)[:self.n] ** 2

    def _pose(self, q, T):
        return self._pose_residual(q, T)

    def _pose_residual(self, q, T, elbow=None):
        frames = self.fk(q)
        O, Z, tip, R = frames[:4]
        e = np.concatenate([(T[:3, 3] - tip) / self.L, so3_log(T[:3, :3] @ R.T)])
        J = np.vstack([cross_rows(Z, tip - O).T / self.L, Z.T])
        if elbow is not None:
            shoulder, joint_count, direction, weight = elbow
            E = frames[4]
            dE = np.zeros((3, self.n))
            dE[:, :joint_count] = cross_rows(Z[:joint_count], E - O[:joint_count]).T
            Ju, u = _unit_jac(E - shoulder, dE)
            e = np.r_[e, weight * (direction - u)]
            J = np.vstack([J, weight * Ju])
        return e, J

    def box(self, q_ref):
        """本拍盒子 lo, hi = 限位 ∩ [q_ref − b, q_ref + b];交集为空的轴取 clip(q_ref) 锁定。"""
        lo, hi = self.lower.copy(), self.upper.copy()
        if self.budget is not None:
            lo, hi = np.maximum(lo, q_ref - self.budget), np.minimum(hi, q_ref + self.budget)
            empty = lo > hi
            lo = np.where(empty, np.clip(q_ref, self.lower, self.upper), lo)
            hi = np.where(empty, lo, hi)
        return lo, hi

    def solve(self, T, q_seed, q_ref, *, continuity=0.0, max_step=None, elbow=None):
        """elbow 可选 (肩心, 肘关节下标, 方向权重)，max_step 为单帧每轴增量 [rad]。"""
        return self._solve(T, q_seed, q_ref, continuity=continuity, max_step=max_step, elbow=elbow)[0]

    def _solve(self, T, q_seed, q_ref, *, continuity=0.0, max_step=None, elbow=None, tracking=False):
        """返回关节解及其完整代价，便于接合时比较同一目标的两个初值。"""
        q_ref = np.asarray(q_ref, float)
        q_seed = np.asarray(q_seed, float)
        lo, hi = self.box(q_ref)
        if max_step is not None:
            if not np.isfinite(max_step) or max_step < 0:
                raise ValueError("max_step 应为有限非负数")
            previous = np.clip(q_seed, self.lower, self.upper)
            frame_lo = np.maximum(self.lower, previous - max_step)
            frame_hi = np.minimum(self.upper, previous + max_step)
            # 补偿盒与本帧可行域分离时,该轴取最近的可行边界。
            lo, hi = np.clip(lo, frame_lo, frame_hi), np.clip(hi, frame_lo, frame_hi)
        if elbow is None:
            evaluate = self._pose
        else:
            shoulder, joint_count, weight = elbow
            direction = unit(self.fk(q_ref)[4] - shoulder)
            task = (shoulder, joint_count, direction, weight)
            evaluate = lambda q, T: self._pose_residual(q, T, task)
        P = np.diag(self.P)
        if tracking:
            P += .1 * nullspace_prior(evaluate(q_ref, T)[1], .1)
        q = np.clip(q_seed, lo, hi)
        e, J = evaluate(q, T)
        cost = e @ e + (q_ref - q) @ (P @ (q_ref - q))
        if continuity:
            delta = q_seed - q
            cost += continuity * (delta @ delta)
        regularization = P + continuity * np.eye(self.n)
        identity = np.eye(self.n)
        lam = 1e-4
        for _ in range(self.iters):
            g = J.T @ e + P @ (q_ref - q)                   # 负梯度
            if continuity:
                g += continuity * (q_seed - q)
            H = J.T @ J + regularization + lam * identity
            dq = box_qp(H, g, lo - q, hi - q)
            qn = q + dq
            en, Jn = evaluate(qn, T)
            cn = en @ en + (q_ref - q - dq) @ (P @ (q_ref - q - dq))
            if continuity:
                delta = q_seed - qn
                cn += continuity * (delta @ delta)
            if cn < cost:                                   # 代价下降:接受并减小阻尼
                q, e, J, cost, lam = qn, en, Jn, cn, max(lam * 0.3, 1e-8)
                if np.max(np.abs(dq)) < 1e-6 and lam < 1e-3:
                    break
            else:                                           # 否则增大阻尼重试
                lam = min(lam * 10.0, 1e3)
        return q, cost
