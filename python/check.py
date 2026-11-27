# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""接入前检查(不接真机):两臂识别结果与警告、末端 RPY 标定状态,再用平滑随机主臂轨迹做影子仿真。

    poinsot-check teleop.json [--seconds 10] [--seed 0] [--q-follower-deg ...]
    poinsot-check arms/master.json arms/follower.json ...(两个臂配置也可以)

报告:逆解末端误差(相对本拍目标)、手部目标残差(构型参考够不着主臂手部姿态的部分)、接合首拍变化、
关节峰值速度、单拍最大跳变、每拍耗时(Python / C)。末端 RPY 未标定时按腕零位对齐做诊断并警告。
注意:这里只能查算法行为;末端 RPY 标定是否摆准、物理上是否对得上,需要真机参照核对。
仿真轨迹是随机的,结果只用于发现明显问题(轴组识别错、末端 RPY 未标定、跳变);上真机前仍需影子运行与低速验证。
"""
from __future__ import annotations

import argparse
import math
import time

import numpy as np

from .config import arms_from_args
from .geometry import so3_log
from .teleop import Poinsot, PoinsotConfig, resolve


def master_trajectory(m, seconds=10.0, dt=0.004, seed=0):
    """限位内的平滑随机主臂轨迹(3 个正弦叠加,0.1–0.4 Hz,幅度为行程的 30%,最多 ±60°)。"""
    rng = np.random.default_rng(seed)
    lo, hi = m.ch.lower, m.ch.upper
    mid, amp = 0.5 * (lo + hi), np.minimum(0.3 * (hi - lo), math.radians(60))
    t = np.arange(int(seconds / dt)) * dt
    f = rng.uniform(0.1, 0.4, (3, m.n)); ph = rng.uniform(0, 2 * np.pi, (3, m.n))
    return np.clip(mid + amp * sum(np.sin(2 * np.pi * f[k] * t[:, None] + ph[k]) for k in range(3)) / 3, lo, hi)


def shadow_run(ik, F, qms, q0, dt=0.004):
    qs, pe, re, rh, us = [], [], [], [], []
    for t, qm in enumerate(qms):
        t0 = time.perf_counter()
        q = ik.engage(qm, q0) if t == 0 else ik.step(qm)
        us.append((time.perf_counter() - t0) * 1e6)
        qs.append(q)
        T, Tq = ik.T, F.ch.fk(q)
        pe.append(np.linalg.norm(T[:3, 3] - Tq[:3, 3]))
        re.append(np.linalg.norm(so3_log(T[:3, :3] @ Tq[:3, :3].T)))
        rh.append(ik.errors()["ref_hand"])
    qs = np.array(qs)
    dq = np.abs(np.diff(qs, axis=0))
    return {"pos": np.array(pe), "rot": np.degrees(re), "ref_hand": np.degrees(rh),
            "vel": np.degrees(dq.max(axis=0)) / dt, "jump": float(np.degrees(dq.max())),
            "engage": np.degrees(np.abs(qs[0] - q0)), "us": np.array(us[1:])}


def _p(x):
    return f"P50 {np.percentile(x, 50):.3g}  P99 {np.percentile(x, 99):.3g}  最大 {np.max(x):.3g}"


def main(argv=None):
    ap = argparse.ArgumentParser(description="poinsot 接入前检查")
    ap.add_argument("configs", nargs="+", help="遥操作配置 teleop.json,或 主臂配置 从臂配置")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--q-follower-deg", type=float, nargs="+", help="接合时从臂当前关节角(度),默认限位内零位")
    a = ap.parse_args(argv)
    if not (math.isfinite(a.seconds) and a.seconds >= 0.1):
        ap.error("--seconds 至少 0.1")
    try:
        M, F = arms_from_args(a.configs)
    except ValueError as e:
        ap.error(str(e))
    q0 = np.clip(np.zeros(F.n), F.ch.lower, F.ch.upper) if a.q_follower_deg is None else np.radians(a.q_follower_deg)
    if q0.shape != (F.n,):
        ap.error(f"--q-follower-deg 需要 {F.n} 个值")
    print("== 臂识别")
    for who, A in (("主臂", M), ("从臂", F)):
        print(f"{who} {A.describe()}")
        print(f"     末端 RPY:{'已标定' if A.hand_calibrated else '未标定'}  side = {A.side}")
        for w in A.warnings:
            print(f"     警告: {w}")
    if M.side != F.side:
        print(f"  警告: 主臂 side = {M.side},从臂 side = {F.side},左右不一致")
    calibrated = M.hand_calibrated and F.hand_calibrated
    cfg = PoinsotConfig() if calibrated else PoinsotConfig(hand_align=True)
    if not calibrated:
        print("  警告: 末端 RPY 未标定 —— 以下按腕零位对齐做诊断;实际接入会报错,先用 poinsot-calib-hand 标定")
    c = resolve(M, F, cfg)
    print(f"行程比 k = {c['k']:.3f}  L = {c['L'] * 1e3:.0f} mm  末端 RPY:{'已标定' if calibrated else '未标定,按腕零位对齐(诊断)'}")

    qms = master_trajectory(M, a.seconds, seed=a.seed)
    print(f"\n== 影子仿真({a.seconds:.0f} s 平滑随机主臂轨迹,4 ms 一拍)")
    r = shadow_run(Poinsot(M, F, cfg), F, qms, q0)
    print(f"逆解末端位置误差 [mm]  {_p(r['pos'] * 1e3)}")
    print(f"逆解末端姿态误差 [°]   {_p(r['rot'])}")
    print(f"手部目标残差 [°]       {_p(r['ref_hand'])}(主臂手部姿态够不着、留给腕限位的部分)")
    print("接合首拍关节变化 [°]  " + " ".join(f"J{i + 1} {v:.0f}" for i, v in enumerate(r["engage"]))
          + "(执行层需从当前角平滑过渡)")
    print("关节峰值速度 [°/s] " + " ".join(f"J{i + 1} {v:.0f}" for i, v in enumerate(r["vel"])))
    print(f"单拍最大关节变化 {r['jump']:.2f}°")
    print(f"每拍耗时 Python  {_p(r['us'])} µs")
    try:
        from .cbackend import PoinsotC, available
        if available():
            rc = shadow_run(PoinsotC(M, F, cfg), F, qms, q0)
            print(f"每拍耗时 C(含 ctypes 调用开销) {_p(rc['us'])} µs")
        else:
            print("C 后端:未找到 libpoinsot(设置 POINSOT_LIB),跳过")
    except Exception as e:                                  # noqa: BLE001
        print(f"C 后端:{e}")
    print("\n说明:随机轨迹含够不着的手部姿态,误差大的拍属正常;重点看有无明显跳变、末端 RPY 是否已标定、警告是否合理。"
          "\n末端 RPY 标定是否摆准只能用真机参照核对(例如摆两三个已知手势,看从臂手是否同向)。")


if __name__ == "__main__":
    main()
