# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""配置文件(JSON)。推荐一个文件管两条臂(遥操作配置):

    { "master": { ...臂配置... }, "follower": { ...臂配置... } }

也可以每条臂单独一个文件(同款臂、同样手部/手柄装配可复用)。臂配置的字段:

    {
      "name": "d3_right",
      "urdf": "d3.urdf",                  // 相对本配置文件
      "base": "base_link",
      "tip": "link7",
      "side": "right",                    // left / right
      "mount_rpy_deg": [0, 0, 0],         // 基座安装角(滚转 俯仰 偏航,度);身体系 x 前 / y 左 / z 上
      "tip_xyz": [0, 0, 0.12],            // 作业点(在 URDF tip link 系),从臂可选
      "tip_rpy_deg": null,                // 末端 RPY:由 poinsot-calib-hand 写入
      "hand_frame": null,                 // 写入 "poinsot_hand_v1" 才算已按公共手部约定标定(只由标定工具写)
      "hand_calibration": null            // 标定方式记录:pose / axes / transfer
    }

其他字段原样保留。
"""
from __future__ import annotations

import json
import math
import os

from .arm_model import ArmModel
from .geometry import base_R
from .urdf import extract_chain

HAND_FRAME = "poinsot_hand_v1"      # 公共手部约定版本:z = 手指方向,x = 掌心法线(朝外),y = z × x
_FROM_CONFIG = object()


def _rpy3(v, path, key):
    if v is None:
        return None
    if not (isinstance(v, (list, tuple)) and len(v) == 3 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v)):
        raise ValueError(f"{path}: {key} 应为 3 个有限数(度)")
    return [float(x) for x in v]


def is_pair(path) -> bool:
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return isinstance(d, dict) and "master" in d and "follower" in d


def load_config(path, arm=None) -> dict:
    """读一条臂的配置。path 是遥操作配置(含 master / follower)时用 arm 指定哪条臂。"""
    with open(path, encoding="utf-8") as f:
        root = json.load(f)
    if isinstance(root, dict) and "master" in root and "follower" in root:
        if arm not in ("master", "follower"):
            raise ValueError(f"{path} 含主从两条臂,需要指定 arm = master / follower")
        d = dict(root[arm])
        d["_root"], d["_arm"] = root, arm
    elif arm is not None:
        raise ValueError(f"{path} 是单臂配置,不能指定 arm")
    else:
        d = root
    for k in ("urdf", "base", "tip"):
        if k not in d:
            raise ValueError(f"{path}: 缺少字段 {k}")
    d.setdefault("name", arm or os.path.splitext(os.path.basename(path))[0])
    d.setdefault("side", "right")
    if d["side"] not in ("left", "right"):
        raise ValueError(f"{path}: side 只能是 left / right")
    for k in ("mount_rpy_deg", "tip_rpy_deg"):
        d[k] = _rpy3(d.get(k), path, k)
    if d.get("tip_xyz") is not None and len(d["tip_xyz"]) != 3:
        raise ValueError(f"{path}: tip_xyz 应为 3 个数(米)")
    d["_dir"] = os.path.dirname(os.path.abspath(path))
    return d


def save_config(path, d):
    """写回配置:保留所有字段,只去掉加载器内部字段(以 _ 开头);遥操作配置只替换对应那条臂。"""
    out = {k: v for k, v in d.items() if not k.startswith("_")}
    if "_root" in d:
        root = dict(d["_root"])
        root[d["_arm"]] = out
        out = root
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
        f.write("\n")


def urdf_path(d) -> str:
    p = d["urdf"]
    return p if os.path.isabs(p) else os.path.join(d.get("_dir", "."), p)


def chain_from_config(d, tip_rpy_deg=_FROM_CONFIG):
    rpy = d.get("tip_rpy_deg") if tip_rpy_deg is _FROM_CONFIG else tip_rpy_deg
    return extract_chain(urdf_path(d), d["base"], d["tip"], d.get("name"), d.get("tip_xyz"), rpy)


def pair_from_config(path):
    """遥操作配置 → (主臂 ArmModel, 从臂 ArmModel)。"""
    return arm_from_config(load_config(path, "master")), arm_from_config(load_config(path, "follower"))


def arms_from_args(paths):
    """命令行:一个遥操作配置,或 主臂配置 + 从臂配置。"""
    if len(paths) == 1:
        return pair_from_config(paths[0])
    if len(paths) == 2:
        return arm_from_config(paths[0]), arm_from_config(paths[1])
    raise ValueError("需要一个遥操作配置文件,或主臂、从臂两个配置文件")


def arm_from_config(path_or_dict) -> ArmModel:
    d = load_config(path_or_dict) if isinstance(path_or_dict, str) else path_or_dict
    m = ArmModel(chain_from_config(d), base_R(d.get("mount_rpy_deg")))
    m.side = d["side"]
    m.hand_calibrated = d.get("hand_frame") == HAND_FRAME
    return m
