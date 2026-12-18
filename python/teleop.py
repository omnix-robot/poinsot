# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""Poinsot:主从异构遥操作逆解(主臂关节角 → 从臂关节角),不需要示教、不需要关节对应表。

每拍:
  ① q_ref = ShapeRef(qm)                  构型参考:上臂/前臂/手朝向与主臂一致
  ② T     = WristMap(qm, clip(q_ref))      目标:腕心按上臂与前臂分别映射,姿态取参考
  ③ q     = PoseIK(T, q_prev, q_ref)       逆解:末端与肘部方向 + 参考先验 + 每轴补偿量

启动时从两臂 URDF 与基座安装角自动求出全部常量(ArmModel)。
速度/加速度限制、通信超时、故障处理由执行层负责。
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .arm_model import ArmModel, FastArm
from .pose_ik import PoseIK, L_mu_for, default_budget_deg, default_weights
from .shape_ref import ShapeRef
from .wrist_map import WristMap

_ELBOW_WEIGHT = 0.5


@dataclass
class PoinsotConfig:
    hand_align: bool | None = None  # None(推荐):两臂都按公共手部约定标定(poinsot-calib-hand)→ R_hand = I;未标定直接报错
                                    # False:两臂 tip 已成对标定一致(旧做法),R_hand = I
                                    # True:腕零位对腕零位(仅诊断/离线;厂商腕零位不同会整体偏转,实测可达 90°)
    rot_from_ref: bool = True       # 目标姿态取参考构型的手部姿态(推荐)
    budget_deg: tuple | None = None  # 每轴补偿量 [°];None = 肩肘 20、腕 180
    weights: tuple | None = None    # 先验逐轴权重;None = 肩肘 1、腕 0.5
    w_hinge: float = 0.3            # 构型参考里肘铰轴项权重
    iters_ref: int = 10             # 构型参考每步 LM 迭代(稳态)
    iters_engage: int = 200         # 接合时构型参考迭代
    iters_ik: int = 8               # 逆解 LM 迭代
    engage_tol: float = 1e-4        # 接合选支代价容差
    L: float | None = None          # 位置/姿态换算长度;None = 按从臂臂长自动(L_mu_for)
    mu: float | None = None
    w_prev: float = 0.1             # 肩肘固定连续项权重。跟踪另有阻尼零空间项。


def resolve(master: ArmModel, follower: ArmModel, cfg: PoinsotConfig, R_b=None):
    """把配置解析成具体常量(Python 后端、C 后端、C 头文件导出共用)。"""
    n, el = follower.n, follower.el
    L, mu = L_mu_for(follower.reach_max)
    L = cfg.L if cfg.L is not None else L
    mu = cfg.mu if cfg.mu is not None else mu
    b = np.radians(np.asarray(cfg.budget_deg if cfg.budget_deg is not None else default_budget_deg(n, el), float))
    w = np.asarray(cfg.weights if cfg.weights is not None else default_weights(n, el), float)
    if b.size != n or w.size != n:
        raise ValueError(f"budget_deg / weights 长度应为 {n}")
    R_b = follower.base_R @ master.base_R.T if R_b is None else np.asarray(R_b, float)
    warnings = []
    hand_align = cfg.hand_align
    if hand_align is None:
        todo = [a.ch.name for a in (master, follower) if not a.hand_calibrated]
        if todo:
            raise ValueError(f"末端 RPY 未标定:{', '.join(todo)}。用 poinsot-calib-hand(pose / axes / transfer)每条臂标定一次;"
                             f"仅做离线诊断可显式传 PoinsotConfig(hand_align=True)")
        hand_align = False
    elif hand_align:
        warnings.append("hand_align=True:手部按腕零位对齐,两厂商腕零位手掌朝向不同时会整体偏转(实测可达 90°),只用于诊断")
    R_hand = master.hand_C.T @ follower.hand_C if hand_align else np.eye(3)
    return {"L": float(L), "mu": float(mu), "budget": b, "weights": w, "R_b": R_b, "R_hand": R_hand,
            "hand_align": bool(hand_align), "warnings": warnings,
            "k": follower.reach_max / master.reach_max, "bend_lock": ShapeRef.BEND_LOCK}


class Poinsot:
    """Python 参考实现。C 后端见 poinsot.cbackend.PoinsotC(接口相同)。

        ik = Poinsot(master_model, follower_model)
        q = ik.engage(qm, q_follower)     # 开始跟随 / 重新接合
        q = ik.step(qm)                   # 之后每拍
    """

    def __init__(self, master: ArmModel, follower: ArmModel, cfg: PoinsotConfig | None = None, R_b=None):
        self.cfg = cfg or PoinsotConfig()
        self.M, self.F = master, follower
        self.n = follower.n
        self.c = c = resolve(master, follower, self.cfg, R_b)
        self.warnings = list(master.warnings) + list(follower.warnings) + c["warnings"]
        self.lo, self.hi = follower.ch.lower, follower.ch.upper
        self.wm = WristMap(master, follower, c["R_b"], R_hand=c["R_hand"], rot_from_ref=self.cfg.rot_from_ref)
        self.sr = ShapeRef(master, follower, c["R_b"], np.clip(np.zeros(self.n), self.lo, self.hi),
                           iters=self.cfg.iters_ref, R_hand=c["R_hand"], w_hinge=self.cfg.w_hinge, w_prev=self.cfg.w_prev)
        self.sr.ENGAGE_TOL = self.cfg.engage_tol
        self.ik = PoseIK(FastArm(follower).fk, self.lo, self.hi, L=c["L"], mu=c["mu"], w_post=c["weights"],
                         budget=c["budget"], iters=self.cfg.iters_ik)
        self.q = None
        self.q_ref = self.T = None

    @classmethod
    def from_config(cls, path, follower_json=None, cfg: PoinsotConfig | None = None):
        """from_config("teleop.json")(主从同一个配置文件),或 from_config("master.json", "follower.json")。"""
        from .config import arms_from_args
        return cls(*arms_from_args([path] if follower_json is None else [path, follower_json]), cfg)

    @property
    def engaged(self):
        return self.q is not None

    def _finish(self, qm, qr, seed, *, engaging=False):
        target = self.wm(qm, np.clip(qr, self.lo, self.hi))
        elbow = (self.F.S, self.F.el, _ELBOW_WEIGHT)
        q, cost = self.ik._solve(target, seed, qr, elbow=elbow, tracking=not engaging)
        if engaging:  # 仅接合时复核，跟踪每拍只做一次末端逆解
            alt, c = self.ik._solve(target, np.clip(qr, self.lo, self.hi), qr, elbow=elbow)
            if np.isfinite(c) and (not np.isfinite(cost) or c + 1e-12 < cost):
                q, cost = alt, c
        if not np.isfinite(cost):
            raise RuntimeError("末端逆解代价非有限")
        if not np.all(np.isfinite(q)):
            raise RuntimeError("末端逆解结果非有限")
        result = q.copy()
        self.T, self.q, self.q_ref = target, q, qr
        return result

    def engage(self, qm, q_seed=None):
        """以当前从臂角选支并开始逆解。省略时沿用上一拍最终解，首次默认限位内零位。"""
        qm = np.asarray(qm, float)
        if q_seed is None:
            q_seed = self.q if self.engaged else np.zeros(self.n)
        seed = np.asarray(q_seed, float)
        if seed.shape != (self.n,) or not np.all(np.isfinite(seed)):
            raise ValueError("从臂接合角度的维数或数值无效")
        seed = np.clip(seed, self.lo, self.hi)
        qr = self.sr.engage(qm, seed, iters=self.cfg.iters_engage)
        return self._finish(qm, qr, seed, engaging=True)

    def step(self, qm):
        if self.q is None:
            raise RuntimeError("先调用 engage()")
        qm = np.asarray(qm, float)
        sr = self.sr
        saved = (sr.q, sr.k_hinge, sr.err_arm, sr.err_hand, sr.err)
        try:
            qr = sr(qm)
            return self._finish(qm, qr, self.q)
        except Exception:
            sr.q, sr.k_hinge, sr.err_arm, sr.err_hand, sr.err = saved
            raise

    def errors(self):
        """本拍末端误差(位置 m、姿态 rad)与构型参考残差。"""
        O, Z, tip, R = self.ik.fk(self.q)[:4]
        from .geometry import so3_log
        return {"pos": float(np.linalg.norm(self.T[:3, 3] - tip)),
                "rot": float(np.linalg.norm(so3_log(self.T[:3, :3] @ R.T))),
                "ref_arm": self.sr.err_arm, "ref_hand": self.sr.err_hand}
