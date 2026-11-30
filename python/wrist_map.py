# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""目标层:腕心映射(按上臂和前臂分别映射)+ 姿态取构型参考。

    W_d = S_f + R_b · (L1_f · unit(E_m − S_m) + L2_f · unit(W_m − E_m))
    R_d = R_f(q_ref)                      (rot_from_ref,默认;q_ref 已夹到限位内)
          或 R_b · R_m · R_hand           (rot_from_ref=False:照搬主臂姿态)
    p_d = W_d + R_d · R_f(q_ref)ᵀ · (tip_f(q_ref) − W_f(q_ref))   (q_ref 处"腕心 → 末端",末端系)

- 上臂与前臂分别沿主臂方向按从臂对应段长重建，保留肘部方向。
- 腕心对腕心:两臂手长不同不会把肩腕距离带偏;腕非球形的臂"腕心 → 末端"随腕关节变化,用 q_ref 取。
- 姿态取参考:手够得着时 q_ref 的手 = 主臂的手,与照搬等价;够不着时目标就是参考在限位内的折中,
  逆解没有动机让肩肘去补姿态(位置随姿态一起让步,否则肩肘又要为位置让步)。
"""
from __future__ import annotations

import numpy as np

from .arm_model import ArmModel, FastArm


class WristMap:
    def __init__(self, master: ArmModel, follower: ArmModel, R_b=None, hand_align=False, rot_from_ref=True, R_hand=None):
        self.M, self.F = master, follower
        self.fm, self.ff = FastArm(master), FastArm(follower)
        # R_b:主物理基座系 → 从物理基座系(默认由两臂安装角求:R_f,base · R_m,baseᵀ)
        self.R_b = follower.base_R @ master.base_R.T if R_b is None else np.asarray(R_b, float)
        # R_hand:主从手部约定差(Poinsot 传入 resolve() 的结果;未给时 hand_align=True 按腕零位对齐,否则 I)
        self.R_hand = np.asarray(R_hand, float) if R_hand is not None else             (master.hand_C.T @ follower.hand_C if hand_align else np.eye(3))
        self.rot_from_ref = rot_from_ref
        self.k = follower.reach_max / master.reach_max
        elbow, wrist = self.ff.fk(np.zeros(follower.n))[4:]
        self.upper_length = np.linalg.norm(elbow - follower.S)
        self.fore_length = np.linalg.norm(wrist - elbow)

    def _wrist_position(self, E, W):
        upper, fore = E - self.M.S, W - E
        n_upper, n_fore = np.linalg.norm(upper), np.linalg.norm(fore)
        if min(n_upper, n_fore) <= 1e-12:
            return self.F.S + self.k * (self.R_b @ (W - self.M.S))
        return self.F.S + self.R_b @ (self.upper_length * upper / n_upper + self.fore_length * fore / n_fore)

    def wrist_target(self, qm):
        E, W = self.fm.fk(np.asarray(qm, float))[4:]
        return self._wrist_position(E, W)

    def __call__(self, qm, q_ref):
        """主臂关节角 qm、构型参考 q_ref(限位内)→ 从臂末端目标 4×4(从臂基座系)。"""
        _, _, _, Rm, Em, Wm = self.fm.fk(np.asarray(qm, float))
        _, _, tip, Rf, _, Wf = self.ff.fk(np.asarray(q_ref, float))
        T = np.eye(4)
        T[:3, :3] = Rf if self.rot_from_ref else self.R_b @ Rm @ self.R_hand
        T[:3, 3] = self._wrist_position(Em, Wm) + T[:3, :3] @ (Rf.T @ (tip - Wf))
        return T
