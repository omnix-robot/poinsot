# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""把两臂模型导出成 C 源文件(常量 poinsot_model),板端/嵌入式不需要 Python 和 URDF 解析:

    poinsot-export teleop.json -o poinsot_model_gen.c [--name POINSOT_MODEL]
    poinsot-export arms/master.json arms/follower.json -o ...(两个臂配置也可以)
    (也接受 urdf:base_link:tip_link 写法,配 --master-rpy / --follower-rpy;此时末端 RPY 视为未标定)

生成的文件只依赖 poinsot.h;用法:extern const poinsot_model POINSOT_MODEL; poinsot_engage(&POINSOT_MODEL, &st, ...)。
"""
from __future__ import annotations

import argparse
import ctypes as C

from .arm_model import ArmModel
from .cbackend import PoinsotModel, build_model
from .teleop import PoinsotConfig
from .urdf import extract_chain


def _c(v, ind=0):
    """ctypes 值 → C 指定初始化器(.field = ...)。"""
    pad = "    " * (ind + 1)
    if isinstance(v, C.Structure):
        items = [f"{pad}.{name} = {_c(getattr(v, name), ind + 1)}" for name, _ in v._fields_]
        return "{\n" + ",\n".join(items) + "\n" + "    " * ind + "}"
    if isinstance(v, C.Array):
        return "{" + ", ".join(_c(x, ind) for x in v) + "}"
    if isinstance(v, float):
        return repr(float(v)) if v == v else "0.0"
    return str(v)


def model_to_c(m: PoinsotModel, name="POINSOT_MODEL", comment="") -> str:
    return ("/* 由 poinsot.export 生成,勿手改。" + comment + " */\n#include \"poinsot.h\"\n\n"
            f"const poinsot_model {name} = {_c(m)};\n")


def _arm(spec, rpy):
    if spec.endswith(".json"):
        from .config import arm_from_config
        return arm_from_config(spec)
    path, base, tip = spec.rsplit(":", 2)
    from .geometry import base_R
    return ArmModel(extract_chain(path, base, tip), base_R(rpy))


def main(argv=None):
    ap = argparse.ArgumentParser(description="导出 poinsot 模型为 C 常量")
    ap.add_argument("configs", nargs="+", help="遥操作配置 teleop.json;或 主臂、从臂两项(.json 或 urdf:base_link:tip_link)")
    ap.add_argument("--master-rpy", type=float, nargs=3, default=[0, 0, 0], help="主臂基座安装角(滚转 俯仰 偏航,度)")
    ap.add_argument("--follower-rpy", type=float, nargs=3, default=[0, 0, 0])
    ap.add_argument("--hand-align", choices=["auto", "on", "off"], default="auto",
                    help="auto(默认):两臂都已按公共约定标定,否则报错;off:旧成对标定;on:腕零位对齐(仅诊断)")
    ap.add_argument("--name", default="POINSOT_MODEL")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args(argv)
    if len(a.configs) == 1:
        from .config import pair_from_config
        M, F = pair_from_config(a.configs[0])
    elif len(a.configs) == 2:
        M, F = _arm(a.configs[0], a.master_rpy), _arm(a.configs[1], a.follower_rpy)
    else:
        ap.error("需要一个遥操作配置,或主臂、从臂两项")
    for who, A in (("主臂", M), ("从臂", F)):
        print(f"{who}: {A.describe()}")
        for w in A.warnings:
            print(f"  警告: {w}")
    cfg = PoinsotConfig(hand_align={"auto": None, "on": True, "off": False}[a.hand_align])
    from .teleop import resolve
    for w in resolve(M, F, cfg)["warnings"]:
        print(f"  警告: {w}")
    m = build_model(M, F, cfg)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(model_to_c(m, a.name, " 配置 " + " ".join(a.configs)))
    print(f"已写出 {a.out}")


if __name__ == "__main__":
    main()
