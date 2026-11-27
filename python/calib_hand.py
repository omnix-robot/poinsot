# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""末端 RPY 标定(tip_rpy_deg):末端 link 到公共手部系的固定旋转,告诉库"手掌朝哪"。每条臂(同款臂 + 同样手部/手柄装配)一次,不需要主从成对、不需要示教轨迹。

为什么需要:URDF 运动学只确定末端系怎么动,末端系到物理掌面的固定旋转可以任取,"手掌朝哪"不在运动学里。
各厂商腕零位时手掌朝向不同(实测某主从臂对相差 90°)。

公共手部约定 poinsot_hand_v1(所有臂统一;两臂都标定后直接配对,R_hand = I):
    z = 手指方向(腕 → 指尖)    x = 掌心法线(从掌心朝外)    y = z × x
    主臂是手柄时:z = 握持时的指向,x = 手掌贴住的一面朝外(按键面等有方向的特征)。

三种标定方式:
  遥操作配置(主从同一个文件)用 --arm master / follower 指定哪条臂。

  pose      摆一个手掌方向已知的姿势,读关节角。默认姿势:手臂下垂、手指朝下、掌心朝大腿;
            也可以任选可达姿势,只要给出手指和掌心在身体系里的方向(肘可以弯,腕被限位挡住就换姿势)。
              poinsot-calib-hand pose teleop.json --arm follower --q-deg 0 0 0 20 0 0 0 --write
              poinsot-calib-hand pose arms/d3_right.json --q-deg ... --fingers forward --palm down --write
  axes      已知 URDF tip link 系里手指、掌心的方向(厂商文档 / CAD),不用动机器人。
              poinsot-calib-hand axes arms/d3_right.json --fingers +z --palm -x --write
  transfer  已有成对标定(两臂 tip 互相对齐、R_hand = I 且已实机验证)时:主臂先用 pose/axes 标定,从臂按同一修正推算。
              poinsot-calib-hand transfer teleop.json --master-old-rpy R P Y --follower-old-rpy R P Y --write
              (或 transfer master.json follower.json ...)

身体系方向:forward / back / left / right / up / down / medial(朝身体中线)/ lateral(朝外侧),或 "x,y,z"。
tip 系方向:+x / -x / +y / -y / +z / -z,或 "x,y,z"。
"""
from __future__ import annotations

import argparse
import math

import numpy as np

from .config import HAND_FRAME, chain_from_config, load_config, save_config
from .geometry import R_to_rpy, base_R, rpy_to_R, so3_log, unit

_BODY = {"forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0),
         "up": (0, 0, 1), "down": (0, 0, -1)}
_TIP = {f"{s}{a}": tuple((1 if s == "+" else -1) * (i == k) for i in range(3))
        for k, a in enumerate("xyz") for s in "+-"}


def _side(side):
    if side not in ("left", "right"):
        raise ValueError("side 只能是 left / right")
    return side


def body_dir(name, side):
    """身体系方向名(或 'x,y,z')→ 单位向量。medial = 朝身体中线(右臂朝左),lateral 相反。"""
    _side(side)
    if name in ("medial", "lateral"):
        v = np.array(_BODY["left" if (side == "right") == (name == "medial") else "right"], float)
    elif name in _BODY:
        v = np.array(_BODY[name], float)
    else:
        v = np.array([float(x) for x in str(name).split(",")])
    return _unit3(v, name)


def tip_dir(name):
    v = np.array(_TIP[name], float) if name in _TIP else np.array([float(x) for x in str(name).split(",")])
    return _unit3(v, name)


def _unit3(v, name):
    if v.shape != (3,) or not np.all(np.isfinite(v)) or np.linalg.norm(v) < 1e-9:
        raise ValueError(f"方向 {name!r} 无效")
    return v / np.linalg.norm(v)


def hand_frame(fingers, palm):
    """手指方向 z、掌心法线 x → 手部系(列 = x y z)。两者需近似垂直(≤ 5°),掌心方向正交化。"""
    z = unit(fingers)
    if abs(float(palm @ z)) > math.sin(math.radians(5)):
        raise ValueError("手指方向与掌心法线不垂直(偏差 > 5°)")
    x = unit(palm - (palm @ z) * z)
    return np.stack([x, np.cross(z, x), z], axis=1)


def standard_hand_R(side, fingers="down", palm="medial"):
    """身体系下的手部系。默认 = 手臂下垂、手指朝下、掌心朝大腿(朝身体中线)。"""
    return hand_frame(body_dir(fingers, side), body_dir(palm, side))


def _rpy_deg(R):
    return [round(math.degrees(v), 6) for v in R_to_rpy(R)]


def calibrate_pose(d, q, side=None, fingers="down", palm="medial"):
    """配置 d、该姿势的关节角 q [rad] → (tip_rpy_deg, 诊断)。tip_xyz 不变(在 URDF tip link 系里给出)。"""
    side = _side(side or d.get("side", "right"))
    ch = chain_from_config(d, tip_rpy_deg=None)
    q = np.asarray(q, float)
    if q.shape != (ch.dof,) or not np.all(np.isfinite(q)):
        raise ValueError(f"关节角应为 {ch.dof} 个有限数,收到 {q.shape}")
    info = {"side": side}
    out = (q < ch.lower - 1e-3) | (q > ch.upper + 1e-3)
    if out.any():
        info["warning_limits"] = f"关节 {[i + 1 for i in np.flatnonzero(out)]} 超出 URDF 限位,检查关节角单位/顺序"
    Rb = base_R(d.get("mount_rpy_deg"))
    R_target = Rb @ standard_hand_R(side, fingers, palm)          # 物理基座系 = base_R · 身体系
    rpy = _rpy_deg(ch.fk(q)[:3, :3].T @ R_target)
    # 合理性检查:手指方向一般大致沿前臂(腕弯 > 60° 少见)。注意:掌心绕手指转错多少都查不出来,只能靠摆姿准确
    from .arm_model import ArmModel
    f = ArmModel(ch, Rb).features(q)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(unit(f["W"] - f["E"]) @ (R_target[:, 2]))))))
    info["fingers_vs_forearm_deg"] = ang
    if ang > 60:
        info["warning"] = f"声明的手指方向与前臂方向相差 {ang:.0f}°:关节角、安装角或姿势描述可能不对"
    return rpy, info


def calibrate_axes(fingers_tip, palm_tip):
    """URDF tip link 系里手指、掌心方向 → tip_rpy_deg。"""
    return _rpy_deg(hand_frame(tip_dir(fingers_tip), tip_dir(palm_tip)))


def transfer(master_old_rpy, master_new_rpy, follower_old_rpy):
    """成对标定迁移:旧标定下 R_hand = I;主臂末端修正 X = R(old)ᵀR(new) 后,从臂同样右乘 X。"""
    X = rpy_to_R(*np.radians(master_old_rpy)).T @ rpy_to_R(*np.radians(master_new_rpy))
    return _rpy_deg(rpy_to_R(*np.radians(follower_old_rpy)) @ X)


def _apply(d, rpy, method, side=None):
    old = d.get("tip_rpy_deg")
    if old is not None:
        dd = math.degrees(np.linalg.norm(so3_log(rpy_to_R(*np.radians(old)).T @ rpy_to_R(*np.radians(rpy)))))
        print(f"  与配置里原 tip_rpy_deg {old} 相差 {dd:.1f}°")
    d["tip_rpy_deg"], d["hand_frame"], d["hand_calibration"] = rpy, HAND_FRAME, method
    if side:
        d["side"] = side


def main(argv=None):
    ap = argparse.ArgumentParser(description="poinsot 末端 RPY 标定(每条臂一次)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pose", help="摆手掌方向已知的姿势标定(默认:手臂下垂、手指朝下、掌心朝大腿)")
    p.add_argument("config")
    p.add_argument("--arm", choices=["master", "follower"], help="遥操作配置里的哪条臂")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--q-deg", type=float, nargs="+", help="该姿势的关节角(度)")
    g.add_argument("--q-rad", type=float, nargs="+", help="该姿势的关节角(弧度)")
    p.add_argument("--side", choices=["left", "right"], help="默认取配置里的 side;给出时一并写回")
    p.add_argument("--fingers", default="down", help="手指方向(身体系),默认 down")
    p.add_argument("--palm", default="medial", help="掌心法线方向(身体系),默认 medial(朝身体中线)")
    p.add_argument("--write", action="store_true", help="写回配置文件")
    x = sub.add_parser("axes", help="直接给出 URDF tip link 系里手指、掌心的方向")
    x.add_argument("config")
    x.add_argument("--arm", choices=["master", "follower"], help="遥操作配置里的哪条臂")
    x.add_argument("--fingers", required=True, help="如 +z")
    x.add_argument("--palm", required=True, help="如 -x")
    x.add_argument("--write", action="store_true")
    t = sub.add_parser("transfer", help="已有成对标定 → 公共约定(主臂已用 pose/axes 标定)")
    t.add_argument("configs", nargs="+", help="遥操作配置,或 主臂配置 从臂配置")
    t.add_argument("--master-old-rpy", type=float, nargs=3, required=True, help="主臂成对标定时的 tip_rpy_deg")
    t.add_argument("--follower-old-rpy", type=float, nargs=3, required=True, help="从臂成对标定时的 tip_rpy_deg")
    t.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)

    if a.cmd == "pose":
        target = a.config
        d = load_config(target, a.arm)
        q = np.radians(a.q_deg) if a.q_deg is not None else np.asarray(a.q_rad)
        rpy, info = calibrate_pose(d, q, a.side, a.fingers, a.palm)
        print(f"{d['name']}({info['side']}):tip_rpy_deg = {rpy}")
        print(f"  手指方向与前臂夹角 {info['fingers_vs_forearm_deg']:.1f}°")
        for k in ("warning", "warning_limits"):
            if k in info:
                print(f"  警告:{info[k]}")
        _apply(d, rpy, "pose", a.side)
    elif a.cmd == "axes":
        target = a.config
        d = load_config(target, a.arm)
        rpy = calibrate_axes(a.fingers, a.palm)
        print(f"{d['name']}:tip_rpy_deg = {rpy}")
        _apply(d, rpy, "axes")
    else:
        if len(a.configs) == 1:
            target = a.configs[0]
            dm, d = load_config(target, "master"), load_config(target, "follower")
        elif len(a.configs) == 2:
            target = a.configs[1]
            dm, d = load_config(a.configs[0]), load_config(target)
        else:
            ap.error("transfer 需要一个遥操作配置,或主臂、从臂两个配置")
        if dm.get("hand_frame") != HAND_FRAME:
            raise SystemExit(f"主臂配置还没有按公共约定 {HAND_FRAME} 标定(先运行 pose 或 axes --write)")
        rpy = transfer(a.master_old_rpy, dm["tip_rpy_deg"], a.follower_old_rpy)
        print(f"{d['name']}:tip_rpy_deg = {rpy}(由主臂修正推算,继承原成对标定的误差)")
        _apply(d, rpy, "transfer")
    if a.write:
        save_config(target, d)
        print(f"已写回 {target}")
    else:
        print("(未写回;加 --write 保存)")


if __name__ == "__main__":
    main()
