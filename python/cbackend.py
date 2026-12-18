# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""C 后端(ctypes 封装 libpoinsot.so / poinsot.dll),接口与 Poinsot 相同:

    ik = PoinsotC(master_model, follower_model)      # 找不到动态库时抛 RuntimeError
    q = ik.engage(qm, q_follower); q = ik.step(qm)

动态库查找顺序:环境变量 POINSOT_LIB → 包目录 → 当前目录(编译见 README)。
"""
from __future__ import annotations

import ctypes as C
import os

import numpy as np

from .arm_model import ArmModel
from .teleop import PoinsotConfig, resolve

MAXN = 8
_D = C.c_double


class PikModel(C.Structure):
    _fields_ = [("n", C.c_int), ("org_R", (_D * 9) * MAXN), ("org_p", (_D * 3) * MAXN), ("axis", (_D * 3) * MAXN),
                ("tip_R", _D * 9), ("tip_p", _D * 3), ("lower", _D * MAXN), ("upper", _D * MAXN),
                ("budget", _D * MAXN), ("use_budget", C.c_int), ("L", _D), ("P", _D * MAXN), ("iters", C.c_int)]


class PikInfo(C.Structure):
    _fields_ = [("pos_err", _D), ("rot_err", _D), ("iters", C.c_int)]


class SrArm(C.Structure):
    _fields_ = [("k", PikModel), ("el", C.c_int), ("S", _D * 3), ("E_loc", _D * 3), ("W_loc", _D * 3),
                ("q_straight", _D), ("fwd", _D * 3)]


class SrModel(C.Structure):
    _fields_ = [("m", SrArm), ("f", SrArm), ("Rb", _D * 9), ("Rhand", _D * 9), ("w_hinge", _D), ("bend_lock", _D), ("w_prev", _D)]


class SrState(C.Structure):
    _fields_ = [("q", _D * MAXN), ("k_hinge", C.c_int), ("err_arm", _D), ("err_hand", _D)]


class PoinsotModel(C.Structure):
    _fields_ = [("sr", SrModel), ("ik", PikModel), ("k", _D), ("rot_from_ref", C.c_int), ("iters_ref", C.c_int),
                ("iters_engage", C.c_int), ("engage_tol", _D)]


class PoinsotState(C.Structure):
    _fields_ = [("sr", SrState), ("q", _D * MAXN), ("q_ref", _D * MAXN), ("T", _D * 16), ("info", PikInfo),
                ("engaged", C.c_int)]


ERRORS = {0: "正常", -1: "模型非法(关节数/肘下标)", -2: "迭代次数 <= 0", -3: "输入含非有限值",
          -4: "肩心/肘点/腕心重合", -5: "求解结果非有限", -10: "尚未接合"}

_lib = None


def _candidates():
    env = os.environ.get("POINSOT_LIB")
    if env:
        yield env
    here = os.path.dirname(os.path.abspath(__file__))
    for d in (here, os.getcwd(), os.path.join(here, "..", "build")):
        for name in ("libpoinsot.so", "poinsot.dll", "libpoinsot.dylib"):
            yield os.path.join(d, name)


def load():
    global _lib
    if _lib is None:
        for p in _candidates():
            if os.path.isfile(p):
                lib = C.CDLL(p)
                dp = C.POINTER(_D)
                pm, ps = C.POINTER(PoinsotModel), C.POINTER(PoinsotState)
                lib.poinsot_check.argtypes = [pm]
                lib.poinsot_engage.argtypes = [pm, ps, dp, dp, dp]
                lib.poinsot_step.argtypes = [pm, ps, dp, dp]
                lib.poinsot_target.argtypes = [pm, dp, dp, dp]
                lib.poinsot_target.restype = None
                for f in (lib.poinsot_check, lib.poinsot_engage, lib.poinsot_step):
                    f.restype = C.c_int
                _lib = lib
                break
    return _lib


def available():
    return load() is not None


def fill_kin(k: PikModel, model: ArmModel):
    ch = model.ch
    n = ch.dof
    if n > MAXN:
        raise ValueError(f"关节数 {n} 超过 {MAXN}")
    k.n = n
    for i, j in enumerate(ch.joints):
        k.org_R[i][:] = j.origin[:3, :3].ravel().tolist()
        k.org_p[i][:] = j.origin[:3, 3].tolist()
        k.axis[i][:] = (np.asarray(j.axis, float) / np.linalg.norm(j.axis)).tolist()
    k.tip_R[:] = ch.tip_offset[:3, :3].ravel().tolist()
    k.tip_p[:] = ch.tip_offset[:3, 3].tolist()
    k.lower[:n] = ch.lower.tolist()
    k.upper[:n] = ch.upper.tolist()


def fill_arm(a: SrArm, model: ArmModel):
    fill_kin(a.k, model)
    a.el = model.el
    a.S[:] = np.asarray(model.S, float).tolist()
    a.E_loc[:] = np.asarray(model.E_local, float)[:3].tolist()
    a.W_loc[:] = np.asarray(model.W_local, float)[:3].tolist()
    a.q_straight = float(model.q_el_straight)
    a.fwd[:] = (np.asarray(model.base_R, float) @ np.array([1.0, 0.0, 0.0])).tolist()


def build_model(master: ArmModel, follower: ArmModel, cfg: PoinsotConfig | None = None, R_b=None) -> PoinsotModel:
    cfg = cfg or PoinsotConfig()
    c = resolve(master, follower, cfg, R_b)
    m = PoinsotModel()
    fill_arm(m.sr.m, master)
    fill_arm(m.sr.f, follower)
    m.sr.Rb[:] = c["R_b"].ravel().tolist()
    m.sr.Rhand[:] = c["R_hand"].ravel().tolist()
    m.sr.w_hinge = float(cfg.w_hinge)
    m.sr.w_prev = float(cfg.w_prev)
    m.sr.bend_lock = float(c["bend_lock"])
    n = follower.n
    fill_kin(m.ik, follower)
    m.ik.budget[:n] = c["budget"].tolist()
    m.ik.use_budget = 1
    m.ik.L = c["L"]
    m.ik.P[:n] = (c["mu"] * c["weights"] ** 2).tolist()
    m.ik.iters = int(cfg.iters_ik)
    m.k = float(c["k"])
    m.rot_from_ref = int(bool(cfg.rot_from_ref))
    m.iters_ref, m.iters_engage = int(cfg.iters_ref), int(cfg.iters_engage)
    m.engage_tol = float(cfg.engage_tol)
    return m


class PoinsotC:
    def __init__(self, master: ArmModel, follower: ArmModel, cfg: PoinsotConfig | None = None, R_b=None):
        lib = load()
        if lib is None:
            raise RuntimeError("找不到 libpoinsot 动态库(设置 POINSOT_LIB 或先编译 cpp/)")
        self._lib, self.n = lib, follower.n
        self._m, self._st = build_model(master, follower, cfg, R_b), PoinsotState()
        self.warnings = list(master.warnings) + list(follower.warnings) + resolve(master, follower, cfg or PoinsotConfig(), R_b)["warnings"]
        rc = lib.poinsot_check(C.byref(self._m))
        if rc != 0:
            raise ValueError(f"模型检查失败:{ERRORS.get(rc, rc)}")
        self.status = 0

    @classmethod
    def from_config(cls, path, follower_json=None, cfg: PoinsotConfig | None = None):
        from .config import arms_from_args
        return cls(*arms_from_args([path] if follower_json is None else [path, follower_json]), cfg)

    @property
    def engaged(self):
        return bool(self._st.engaged)

    @property
    def q(self):
        return np.array(self._st.q[:self.n]) if self.engaged else None

    @property
    def q_ref(self):
        return np.array(self._st.q_ref[:self.n])

    @property
    def T(self):
        return np.array(self._st.T[:]).reshape(4, 4)

    def _ret(self, rc, q):
        self.status = int(rc)
        if rc != 0:
            raise RuntimeError(f"poinsot 返回 {rc}:{ERRORS.get(rc, '')}")
        return q

    def engage(self, qm, q_seed=None):
        dp = C.POINTER(_D)
        qm = np.ascontiguousarray(qm, float)
        q = np.empty(self.n)
        seed = None if q_seed is None else np.ascontiguousarray(q_seed, float)
        if seed is not None and (seed.shape != (self.n,) or not np.all(np.isfinite(seed))):
            raise ValueError("从臂接合角度的维数或数值无效")
        rc = self._lib.poinsot_engage(C.byref(self._m), C.byref(self._st), qm.ctypes.data_as(dp),
                                     None if seed is None else seed.ctypes.data_as(dp), q.ctypes.data_as(dp))
        return self._ret(rc, q)

    def step(self, qm):
        dp = C.POINTER(_D)
        qm = np.ascontiguousarray(qm, float)
        q = np.empty(self.n)
        rc = self._lib.poinsot_step(C.byref(self._m), C.byref(self._st), qm.ctypes.data_as(dp), q.ctypes.data_as(dp))
        return self._ret(rc, q)

    def errors(self):
        i = self._st.info
        return {"pos": i.pos_err, "rot": i.rot_err, "ref_arm": self._st.sr.err_arm, "ref_hand": self._st.sr.err_hand}
