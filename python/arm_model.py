# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""臂模型:从 URDF 运动链自动求出特征量(启动时算一次),以及快速正运动学。

特征量(全部由 URDF 求出,不需要示教):
  S    肩心:肩部各轴的最小二乘交点(基座系常量)
  W    腕心:腕部各轴的最小二乘交点,投影到第一根腕轴上,存成"肘关节转动后"系常量 W_local
  E    肘点:肘轴上离肩腕连线最近的点,存成"肘关节转动前"系常量 E_local
  q_el_straight  肘伸直点:沿肘轴看,腕心转到肩心正对面的关节角(几何解析解)
  reach_max      伸直时的肩腕长度
  hand_C         中立腕时末端系在"前臂系"里的朝向(用于两臂末端轴向约定不同的臂对)

关节分组:7 轴 = 肩 3 + 肘 1 + 腕 3;6 轴 = 肩 2 + 肘 1 + 腕 3。
"""
from __future__ import annotations

import math

import numpy as np

from .geometry import axis_rot, lsq_point, pick_peak, unit
from .urdf import ArmChain


class ArmModel:
    def __init__(self, chain: ArmChain, base_R=None):
        self.ch = chain
        self.n = chain.dof
        if self.n == 7:
            self.sh, self.el, self.wr = [0, 1, 2], 3, [4, 5, 6]
        elif self.n == 6:
            self.sh, self.el, self.wr = [0, 1], 2, [3, 4, 5]
        else:
            raise ValueError(f"只支持 6/7 轴人形臂,当前 {self.n} 轴")
        self.base_R = np.eye(3) if base_R is None else np.asarray(base_R, float)
        self.hand_calibrated = False    # 末端 RPY 已按公共约定标定(由 config 的 hand_frame 设置,见 calib_hand)
        self.side = "right"
        self.warnings = []          # 加载检查:几何前提不满足时给出提示(不改变计算)
        q0 = np.zeros(self.n)
        fr = self.frames(q0)

        S, self.res_s, cond = lsq_point([(fr["o"][i], fr["z"][i]) for i in self.sh])
        if cond > 1e3:
            self.warnings.append(f"肩部轴线接近平行(条件数 {cond:.0f}),肩心不可信")
        self.S = S

        W, self.res_w, cond = lsq_point([(fr["o"][i], fr["z"][i]) for i in self.wr])
        if cond > 1e3:
            self.warnings.append(f"腕部轴线接近平行(条件数 {cond:.0f}),腕心不可信")
        o5, z5 = fr["o"][self.wr[0]], unit(fr["z"][self.wr[0]])
        W0 = W
        W = o5 + ((W - o5) @ z5) * z5                       # 投影到第一根腕轴:腕心只随 J1..J肘 运动
        self.wrist_shift = float(np.linalg.norm(W - W0))
        if self.wrist_shift > 0.05:
            self.warnings.append(f"腕心投影到 J{self.wr[0] + 1} 轴移动了 {self.wrist_shift * 1e3:.0f} mm,腕部严重非球形")
        self.W_local = np.linalg.inv(fr["T_after"][self.el]) @ np.append(W, 1.0)

        oe, ze = fr["o"][self.el], fr["z"][self.el]
        sw = unit(W - S)
        A = np.array([[ze @ ze, -ze @ sw], [ze @ sw, -sw @ sw]])
        rhs = np.array([(S - oe) @ ze, (S - oe) @ sw])
        try:
            t, _ = np.linalg.solve(A, rhs)
        except np.linalg.LinAlgError:
            t = 0.0
        E = oe + t * ze
        self.E_local = np.linalg.inv(fr["T_before"][self.el]) @ np.append(E, 1.0)
        self.L1 = float(np.linalg.norm(E - S))
        self.L2 = float(np.linalg.norm(W - E))

        # 伸直点(几何解析解):只转肘时腕心绕肘轴走圆。零位下 d = o_el − S、v = W − o_el,
        # 沿肘轴分量不随转动变;垂直分量 v⊥ 转到与 d⊥ 同向时 |W − S| 最大 → 伸直点 = 从 v⊥ 转到 d⊥ 的有向角。
        def sw2(x):
            q = q0.copy()
            q[self.el] = x
            f = self.features(q)
            d_ = f["W"] - f["S"]
            return float(d_ @ d_)
        ze = unit(fr["z"][self.el])
        d, v = oe - S, W - oe
        dp, vp = d - (d @ ze) * ze, v - (v @ ze) * ze
        if min(np.linalg.norm(dp), np.linalg.norm(vp)) < 1e-3:
            self.warnings.append(f"J{self.el + 1} 轴几乎穿过肩心或腕心(垂直距离 < 1 mm),伸直点不确定")
        self.q_el_straight = pick_peak(math.atan2(float(ze @ np.cross(vp, dp)), float(vp @ dp)),
                                       chain.lower[self.el], chain.upper[self.el], sw2)
        self.reach_max = math.sqrt(sw2(self.q_el_straight))
        f_st = self.features(np.where(np.arange(self.n) == self.el, self.q_el_straight, 0.0))
        self.elbow_offset = float(np.linalg.norm(np.cross(f_st["E"] - f_st["S"], unit(f_st["W"] - f_st["S"]))))
        lo_e, hi_e = chain.lower[self.el], chain.upper[self.el]
        if min(self.q_el_straight - lo_e, hi_e - self.q_el_straight) < 1e-3:
            self.warnings.append(f"伸直点落在 J{self.el + 1} 限位边上({self.q_el_straight:.3f} rad),肘只能弯向一侧")
        fa = unit(f_st["W"] - f_st["E"])
        z5s = unit(f_st["fr"]["z"][self.wr[0]])
        ang = math.degrees(math.acos(min(1.0, abs(float(fa @ z5s)))))
        if ang > 20:
            self.warnings.append(f"J{self.wr[0] + 1} 轴与前臂方向夹角 {ang:.0f}°,不像前臂自转轴(关节分组可能不对)")
        if any(j.continuous for j in chain.joints):
            self.warnings.append("链上有连续关节:不做角度展开,参考与当前解相差 2π 时会跳")

        # 手部约定 C:中立腕时末端系在前臂系(x = 肘→腕,z = 肘铰轴正交化)里的朝向,只取决于 URDF
        qn = np.clip(np.zeros(self.n), chain.lower, chain.upper)
        bend = 0.8 if hi_e - self.q_el_straight > self.q_el_straight - lo_e else -0.8
        qn[self.el] = np.clip(self.q_el_straight + bend, lo_e, hi_e)
        fn = self.features(qn)
        x = unit(fn["W"] - fn["E"])
        z = fn["a"] - (fn["a"] @ x) * x
        z = z / np.linalg.norm(z)
        self.hand_C = np.stack([x, np.cross(z, x), z], axis=1).T @ fn["R"]

    def frames(self, q):
        """各关节原点 o_i、转轴 z_i(基座系)与转动前/后的齐次变换。"""
        T = np.eye(4)
        o, z, Tb, Ta = [], [], [], []
        for j, qi in zip(self.ch.joints, q):
            T = T @ j.origin
            Tb.append(T.copy())
            o.append(T[:3, 3].copy())
            z.append(T[:3, :3] @ j.axis)
            T = T @ axis_rot(j.axis, qi)
            Ta.append(T.copy())
        return {"o": o, "z": z, "T_before": Tb, "T_after": Ta, "tip": T @ self.ch.tip_offset}

    def features(self, q, fr=None):
        fr = fr or self.frames(q)
        W = (fr["T_after"][self.el] @ self.W_local)[:3]
        E = (fr["T_before"][self.el] @ self.E_local)[:3]
        return {"S": self.S, "E": E, "W": W, "a": fr["z"][self.el], "R": fr["tip"][:3, :3],
                "p": fr["tip"][:3, 3], "fr": fr}

    def describe(self):
        kind = "标准 SRS" if self.res_s < 1e-4 and self.res_w < 1e-4 and self.elbow_offset < 1e-4 else \
            "肘偏置型" if self.elbow_offset >= 1e-4 and self.res_w < 1e-4 else \
            "腕偏置型" if self.res_w >= 1e-4 else "其他"
        return (f"{self.ch.name}: {self.n} 轴 {kind} | 肩残差 {self.res_s * 1e3:.1f} mm 腕残差 {self.res_w * 1e3:.1f} mm "
                f"肘偏置 {self.elbow_offset * 1e3:.1f} mm | 上臂 {self.L1 * 1e3:.0f} mm 前臂 {self.L2 * 1e3:.0f} mm "
                f"伸直肩腕 {self.reach_max * 1e3:.0f} mm(J{self.el + 1} = {self.q_el_straight:.3f} rad)")


class FastArm:
    """快速正运动学:一次算出各关节原点 O、转轴 Z、末端位置/姿态、肘点 E、腕心 W(基座系)。"""

    def __init__(self, model: ArmModel):
        self.m = model
        ch = model.ch
        n = ch.dof
        self.n, self.el = n, model.el
        B0, B1, B2, P0, RA = [], [], [], [], []
        for j in ch.joints:
            a = unit(np.asarray(j.axis, float))
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            KK = K @ K
            R0 = j.origin[:3, :3]
            B0.append(R0 + R0 @ KK); B1.append(R0 @ K); B2.append(R0 @ KK)   # R0·Rot(a,q) = B0 + sin q·B1 − cos q·B2
            P0.append(j.origin[:3, 3]); RA.append(R0 @ a)
        self.B0, self.B1, self.B2 = np.array(B0), np.array(B1), np.array(B2)
        self.PA = np.stack([np.stack([P0[i], RA[i]], axis=1) for i in range(n)])
        self.Ec = ch.joints[model.el].origin[:3, :3] @ model.E_local[:3]
        self.Wl = model.W_local[:3]
        self.tip_p = ch.tip_offset[:3, 3].copy()
        self.tip_R = ch.tip_offset[:3, :3].copy()
        self._Rs = np.empty((n + 1, 3, 3))
        self._Rs[0] = np.eye(3)

    def fk(self, q):
        s, c = np.sin(q), np.cos(q)
        Ms = self.B0 + s[:, None, None] * self.B1 - c[:, None, None] * self.B2
        n, el, Rs = self.n, self.el, self._Rs
        for i in range(n):
            np.matmul(Rs[i], Ms[i], out=Rs[i + 1])
        PZ = np.matmul(Rs[:n], self.PA)
        O = np.cumsum(PZ[:, :, 0], axis=0)
        Z = PZ[:, :, 1].copy()
        Rn = Rs[n]
        tip = O[-1] + Rn @ self.tip_p
        Rt = Rn @ self.tip_R
        E = O[el] + Rs[el] @ self.Ec
        W = O[el] + Rs[el + 1] @ self.Wl
        return O, Z, tip, Rt, E, W
