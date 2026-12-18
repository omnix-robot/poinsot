# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""构型参考 ShapeRef:让从臂的上臂、前臂、手的朝向与主臂一致(不需要关节对应表,也不需要示教)。

两步盒约束 LM(热启动,每拍一次;7 轴 = 肩 3 + 肘 1 + 腕 3):
  ① 肩肘 J1..J肘:  min |u_f − R_b u_m|² + |f_f − R_b f_m|² + w_h²|a_f − k R_b a_m|²
  ② 固定肩肘,腕在真实限位内:  min |log(R_b R_m R_hand · R_f(q)ᵀ)|²
     u = (E − S)/|E − S| 上臂方向,f = (W − E)/|W − E| 前臂方向,a = 肘铰轴,R = 末端姿态,
     k = 铰轴对齐符号(两臂肘都离各自伸直点 > 10° 且 k·cos(a_m, a_f) > 0.5 时锁定)。

跟踪时两步均使用本层起点雅可比，按阻尼零空间矩阵惩罚相对上一拍的关节运动。

为什么分两步:手够不着(腕贴限位)时,联合代价会让肩肘去补手 → 肘被拉过伸直点、参考翻支。
分两步后肩肘只看形状,腕在限位内尽量对齐手,够不着的部分留成手部误差。
"""
from __future__ import annotations

import numpy as np

from .arm_model import ArmModel, FastArm
from .geometry import _unit_jac, cross_rows, so3_log
from .pose_ik import box_qp, nullspace_prior


def _unit_dot(a, b):
    return float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))


def _cos(a, b, eps=1e-9):
    """两向量夹角余弦;任一范数过小或结果非有限时返回 None(调用方据此不做判断)。与 C cos3 一致。"""
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if not (np.isfinite(na) and np.isfinite(nb)) or na < eps or nb < eps:
        return None
    c = float(a @ b) / (na * nb)
    return c if np.isfinite(c) else None


class ShapeRef:
    BEND_LOCK = float(np.radians(10.0))      # 两臂肘都离自身伸直点 > 10° 才锁定铰轴对齐符号
    ENGAGE_TOL = 1e-4                        # 接合选支:第一层代价差在此以内视为等价,取离种子肩肘最近的
    EQUIV_TOL = 0.02                         # 两支上臂、前臂方向差都小于它 [rad] 才算同形状(可比剩余行程)
    ROOM_TOL = 1e-6                          # 剩余行程差在此以内视为相同 [rad]
    FLEX_H = 0.05                            # 弯肘时腕心运动方向的尺度 = 步长 FLEX_H 的中心差分 [rad]
    FWD_MIN = 0.3                            # 腕心运动方向与身体前方夹角余弦 |cos| 小于它时判断不了"往前弯"
    TAN_MIN = 0.9                            # 两支弯肘时腕心运动方向 |cos| ≥ 它才算同一物理弯曲方向
    HINGE_MIN = 0.9                          # 两支肘铰轴 cos ≤ −它才算镜像支(铰轴近似反向)

    def __init__(self, master: ArmModel, follower: ArmModel, R_b, q_init, iters=10, hand_align=False, w_hinge=0.3, R_hand=None,
                 w_prev=0.1):
        self.M, self.F = master, follower
        self.fm, self.ff = FastArm(master), FastArm(follower)
        self.R_b = np.asarray(R_b, float)
        self.q = np.array(q_init, float)
        self.lo, self.hi = follower.ch.lower, follower.ch.upper
        self.fwd = follower.base_R @ np.array([1.0, 0.0, 0.0])      # 身体系前方在从臂基座系里的方向(选支判断"往前弯")
        self.iters = iters
        self.n = follower.n
        # 手部约定差 R_hand:Poinsot 传入 resolve() 的结果(两臂按公共约定标定后 = I);
        # 未给时 hand_align=True 按腕零位对齐(C_mᵀ·C_f),否则 I
        self.R_hand = np.asarray(R_hand, float) if R_hand is not None else             (master.hand_C.T @ follower.hand_C if hand_align else np.eye(3))
        self.w_hinge = w_hinge
        if not (np.isfinite(w_prev) and w_prev >= 0):
            raise ValueError(f"w_prev 应为有限且 ≥ 0 的数,收到 {w_prev}")
        self.w_prev = float(w_prev)
        self.k_hinge = None
        self.err_arm = self.err_hand = self.err = 0.0

    def master_dirs(self, qm):
        O, Z, tip, R, E, W = self.fm.fk(np.asarray(qm, float))
        S, Rb = self.M.S, self.R_b
        return Rb @ ((E - S) / np.linalg.norm(E - S)), Rb @ ((W - E) / np.linalg.norm(W - E)), Rb @ R @ self.R_hand

    def _arm_residual(self, q, u_d, f_d, h_d):
        """第一步:上臂/前臂方向 + 肘铰轴,只与 J1..J肘 有关。"""
        O, Z, tip, R, E, W = self.ff.fk(q)
        S, el, n = self.F.S, self.F.el, self.n
        dE = np.zeros((3, n)); dW = np.zeros((3, n))
        dE[:, :el] = cross_rows(Z[:el], E - O[:el]).T          # E 在 J肘 转动前系:只随 J1..J(肘−1)
        dW[:, :el + 1] = cross_rows(Z[:el + 1], W - O[:el + 1]).T
        Ju, u = _unit_jac(E - S, dE)
        Jf, f = _unit_jac(W - E, dW - dE)
        e, J = np.concatenate([u_d - u, f_d - f]), np.vstack([Ju, Jf])
        if h_d is not None:                                     # 铰轴 a = Z[el]:da/dq_j = z_j × a(j < 肘)
            a = Z[el]
            Ja = np.zeros((3, n))
            Ja[:, :el] = np.cross(Z[:el], a).T
            e = np.concatenate([e, self.w_hinge * (h_d - a)])
            J = np.vstack([J, self.w_hinge * Ja])
        return e, J

    def _hand_residual(self, q, R_d):
        """第二步:末端姿态。"""
        O, Z, tip, R, E, W = self.ff.fk(q)
        return so3_log(R_d @ R.T), Z.T

    def _lm(self, q, res, lo, hi, active=slice(None), w_prev=0., tracking=False):
        """盒约束 LM(与 pose_ik 同一个 box_qp)。不能先解无约束步再裁剪:关节贴限位时其余关节的步长按"它还能动"算,
        整步失效、LM 反复拒绝,误差积压到离开限位那一拍一次释放。"""
        e, J = res(q)
        task_cost = cost = e @ e
        prior = np.zeros((self.n, self.n))
        block = prior[active, active]
        if tracking:
            block[:] = 1.5 * nullspace_prior(J[:, active], .4)
        block += w_prev**2 * np.eye(len(block))
        if not np.all(np.isfinite(prior)):
            raise ValueError("连续项权重非有限")
        start, lam = q, 1e-4
        for _ in range(self.iters):
            H = J.T @ J + prior + lam * np.eye(self.n)
            g = J.T @ e + prior @ (start - q)
            low, high = lo - q, hi - q
            dq = box_qp(H, g, low, high)
            qn = q + dq
            en, Jn = res(qn)
            task = en @ en
            delta = start - qn
            cn = task + delta @ prior @ delta
            if cn < cost:
                task_cost = task
                q, e, J, cost, lam = qn, en, Jn, cn, max(lam * 0.3, 1e-8)
                if np.max(np.abs(dq)) < 1e-7:
                    break
            else:
                lam = min(lam * 10, 1e3)
        return q, task_cost

    # ---------------------------------------------------------------- 接合:多分支候选
    def _wrap_arm(self, s):
        """肩肘(J1..J肘)每轴在 x、x ± 2π 中取落在限位内的等价角,没有则返回 None(不截断到端点)。
        腕关节不参与第一层,候选的腕角一律沿用种子,不在这里检查。"""
        out = s.copy()
        for j in range(self.F.el + 1):
            for x in (s[j], s[j] - 2 * np.pi, s[j] + 2 * np.pi):
                if self.lo[j] <= x <= self.hi[j]:
                    out[j] = x
                    break
            else:
                return None
        return out

    def _geom(self, q):
        """一次正运动学取选支用的几何量:上臂、前臂单位方向,肘铰轴 a,J肘 正向转动时腕心的运动方向
        t = 2 sin(FLEX_H)·a × (W − O肘)(= 步长 ±FLEX_H 的中心差分,保持原退化门槛的尺度)。"""
        O, Z, tip, R, E, W = self.ff.fk(q)
        a = Z[self.F.el]
        with np.errstate(invalid="ignore", divide="ignore"):
            u, f = (E - self.F.S) / np.linalg.norm(E - self.F.S), (W - E) / np.linalg.norm(W - E)
        return u, f, a, 2.0 * np.sin(self.FLEX_H) * np.cross(a, W - O[self.F.el])

    def _flex_sign(self, q, t):
        """q 这一支的弯肘方向(t = 该支 J肘 正向转动时腕心速度方向)。肘离伸直点 > BEND_LOCK 时 = 当前弯的方向
        (人的肘不会反弯这么多);否则(近伸直,接合时主臂常轻微反弯几度)取"往前弯":人形臂肘向身体前方弯,
        看 t 沿身体前方的分量。分量太小(如手臂伸直指向正前方)或向量退化时判断不了,返回 None。"""
        d = q[self.F.el] - self.F.q_el_straight
        if abs(d) > self.BEND_LOCK:
            return 1.0 if d > 0 else -1.0
        c = _cos(t, self.fwd)
        return None if c is None or abs(c) < self.FWD_MIN else (1.0 if c > 0 else -1.0)

    def _room(self, q, sgn):
        """肘往 sgn 方向还剩的行程 [rad]。"""
        el = self.F.el
        return self.hi[el] - q[el] if sgn > 0 else q[el] - self.lo[el]

    def _prefer_room(self, q0, near):
        """q0 = 原规则选出的支。先定它的弯肘方向 s0,弯肘时腕心运动方向 t0 = s0·t(q0)(定不了就保持 q0)。
        其他候选须同时满足才可能换:与 q0 同形状(上臂、前臂方向差 < EQUIV_TOL);肘铰轴与 q0 的近似反向
        (cos ≤ −HINGE_MIN,即镜像支,不是同一支上略有差别的解);t 与 t0 共线(|cos| ≥ TAN_MIN)。
        它的弯肘方向取让腕心沿 t0 运动的一侧,往该方向剩余行程比当前最长的多 ROOM_TOL 以上才换。
        两支因此比较的是同一个物理弯肘方向的余量;任何方向向量退化都不换。"""
        el = self.F.el
        u0, f0, a0, t0 = self._geom(q0)
        s0 = self._flex_sign(q0, t0)
        if s0 is None:
            return q0
        t0 = s0 * t0
        best, r_best = q0, self._room(q0, s0)
        for q in near:
            if np.max(np.abs(q[:el + 1] - q0[:el + 1])) <= 1e-3:
                continue
            u, f, a, t = self._geom(q)
            cu, cf, ca, c = _cos(u, u0), _cos(f, f0), _cos(a, a0), _cos(t, t0)
            if None in (cu, cf, ca, c) or np.arccos(np.clip(cu, -1.0, 1.0)) >= self.EQUIV_TOL \
                    or np.arccos(np.clip(cf, -1.0, 1.0)) >= self.EQUIV_TOL or ca > -self.HINGE_MIN or abs(c) < self.TAN_MIN:
                continue
            r = self._room(q, 1.0 if c > 0 else -1.0)
            if r > r_best + self.ROOM_TOL:
                best, r_best = q, r
        return best

    def _arm_stage(self, qm, q0):
        """只解第一层(肩肘),不锁 k、不解腕;接合选支用。"""
        u_d, f_d, _ = self.master_dirs(qm)
        h_d = None
        if self.w_hinge > 0:
            a_m = self.R_b @ self.fm.fk(np.asarray(qm, float))[1][self.M.el]
            h_d = (1.0 if a_m @ self.ff.fk(q0)[1][self.F.el] >= 0 else -1.0) * a_m
        return self._lm(q0, lambda x: self._arm_residual(x, u_d, f_d, h_d), self.lo, self.hi)

    def engage(self, qm, q_seed=None, iters=200):
        """接合选支(只用 URDF 求出的量)。候选只含肩肘(J1..J肘),腕角一律沿用种子(第一层与腕无关):
          ① 种子 × {肘弯向伸直点两侧(限位与该侧有交集才生成)} × {J肘−1 转 0 / π};
          ② 每个候选解的同形状镜像支:J肘−1 转 π、肘关于伸直点取反(从解出发生成;从种子转 π 常会越限,
             如 NERO J3 ±158°:0+π 越限,而该支的解 J3 = −51°+180° 在限位内);
          肩肘限位内才加,去重,各解第一层。选支:第一层代价在 ENGAGE_TOL 以内的取离种子肩肘最近的;
          再在同形状的镜像支里取往同一物理弯曲方向剩余行程最长的(否则主臂继续弯会顶限位,如 NERO J4 −58°/+123°;
          见 _prefer_room、_flex_sign)。
        选定肩肘后按正常一拍(两步 + k 锁定)以 iters 次迭代收敛。"""
        qm = np.asarray(qm, float)
        el, qs = self.F.el, self.F.q_el_straight
        lo_e, hi_e = self.lo[el], self.hi[el]
        base = np.clip(np.asarray(self.q if q_seed is None else q_seed, float), self.lo, self.hi)
        bend = max(abs(float(qm[self.M.el]) - self.M.q_el_straight), 0.3)
        seeds = [base]

        def add(s):
            s = self._wrap_arm(s)
            if s is not None and all(np.max(np.abs(s[:el + 1] - t[:el + 1])) > 1e-3 for t in seeds):
                seeds.append(s)
                return s
            return None

        for side in (1.0, -1.0):
            if (side > 0 and hi_e <= qs) or (side < 0 and lo_e >= qs):
                continue                                          # 限位与这一侧没有交集
            for flip in (0.0, np.pi):
                s = base.copy()
                s[el] = np.clip(qs + side * bend, lo_e, hi_e)
                s[el - 1] += flip
                add(s)
        it0, self.iters = self.iters, iters
        try:
            sols = [self._arm_stage(qm, s) for s in seeds]
            for q, c in list(sols):
                if not (np.isfinite(c) and np.all(np.isfinite(q))):
                    continue
                s = base.copy(); s[:el + 1] = q[:el + 1]
                s[el - 1] += np.pi; s[el] = 2 * qs - q[el]
                if add(s) is not None:
                    sols.append(self._arm_stage(qm, seeds[-1]))
        finally:
            self.iters = it0
        sols = [(q, c) for q, c in sols if np.isfinite(c) and np.all(np.isfinite(q))]
        if not sols:
            raise RuntimeError("接合失败:所有候选的第一层求解都不收敛")
        c_min = min(c for _, c in sols)
        near = [q for q, c in sols if c <= c_min + self.ENGAGE_TOL]
        q_arm = self._prefer_room(min(near, key=lambda q: np.max(np.abs(q[:el + 1] - base[:el + 1]))), near)
        start = base.copy(); start[:el + 1] = q_arm[:el + 1]
        saved = (self.q, self.k_hinge, self.err_arm, self.err_hand, self.err)
        self.q, self.k_hinge, self.iters = start, None, iters
        try:
            return self._step(qm, tracking=False)
        except Exception:
            self.q, self.k_hinge, self.err_arm, self.err_hand, self.err = saved   # 末步失败:恢复接合前状态(与 C 一致)
            raise
        finally:
            self.iters = it0

    # ---------------------------------------------------------------- 每拍
    def __call__(self, qm, *, max_step=None):
        return self._step(qm, max_step=max_step)

    def _step(self, qm, *, max_step=None, tracking=True):
        if max_step is not None and (not np.isfinite(max_step) or max_step < 0):
            raise ValueError("max_step 应为有限非负数")
        u_d, f_d, R_d = self.master_dirs(qm)
        el = self.F.el
        h_d, a_m, k = None, None, None
        if self.w_hinge > 0:
            a_m = self.R_b @ self.fm.fk(np.asarray(qm, float))[1][self.M.el]
            k = self.k_hinge
            if k is None:                                   # 未锁定:取离当前构型近的符号
                k = 1.0 if a_m @ self.ff.fk(self.q)[1][self.F.el] >= 0 else -1.0
            h_d = k * a_m
        # ① 肩肘对齐形状(热启动先夹回限位内:接合种子可能是略超 URDF 限位的实测关节角)
        q0 = np.clip(self.q, self.lo, self.hi)
        lo, hi = self.lo.copy(), self.hi.copy()
        if max_step is not None:
            lo = np.maximum(lo, q0 - max_step)
            hi = np.minimum(hi, q0 + max_step)
        q, c_arm = self._lm(q0, lambda x: self._arm_residual(x, u_d, f_d, h_d),
                                      lo, hi, slice(el + 1), self.w_prev, tracking)
        lock = None
        if a_m is not None and self.k_hinge is None and \
                abs(float(qm[self.M.el]) - self.M.q_el_straight) > self.BEND_LOCK and \
                abs(float(q[el]) - self.F.q_el_straight) > self.BEND_LOCK:
            # 只在两臂都明显弯肘时锁定本拍所用符号(伸直时铰轴方向任意,那时锁定会锁错)
            if k * _unit_dot(a_m, self.ff.fk(q)[1][el]) > 0.5:
                lock = k
        # ② 在同一帧限位盒内固定肩肘,用腕对齐手部姿态。
        lo[:el + 1] = hi[:el + 1] = q[:el + 1]
        q, c_hand = self._lm(q, lambda x: self._hand_residual(x, R_d),
                                        lo, hi, slice(el + 1, None), tracking=tracking)
        if not (np.all(np.isfinite(q)) and np.isfinite(c_arm) and np.isfinite(c_hand)):
            raise RuntimeError("构型参考求解结果非有限(本拍不提交,状态保持上一拍)")   # 与 C sr_step 返回 SR_ERR_SOLVE 一致
        self.q = q                                               # 整拍成功才提交状态(含铰轴符号锁定)
        if lock is not None:
            self.k_hinge = lock
        self.err_arm, self.err_hand = float(np.sqrt(c_arm)), float(np.sqrt(c_hand))
        self.err = float(np.sqrt(c_arm + c_hand))
        return q
