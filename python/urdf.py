# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""从 URDF 抽出单臂运动链(base_frame → tip_frame)。

- 固定关节合并进下一个活动关节的 origin;
- continuous 关节按 ±continuous_limit(默认 ±2π)处理;
- 可选 tip_xyz / tip_rpy_deg(末端右乘)定义作业点,例如夹爪中心;
- 只支持转动关节(revolute / continuous)。
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

from .geometry import R_to_rpy, axis_rot, rpy_to_R


@dataclass
class ChainJoint:
    name: str
    origin: np.ndarray          # 4×4:父活动关节系(或基座)→ 本关节系
    axis: np.ndarray            # 关节系下的单位转轴
    lower: float
    upper: float
    velocity: float
    continuous: bool


@dataclass
class ArmChain:
    name: str
    base: str
    tip: str
    joints: list
    tip_offset: np.ndarray      # 4×4:最后一个活动关节系 → 末端作业点
    source_urdf: str = ""
    meta: dict = field(default_factory=dict)

    @property
    def dof(self):
        return len(self.joints)

    @property
    def lower(self):
        return np.array([j.lower for j in self.joints])

    @property
    def upper(self):
        return np.array([j.upper for j in self.joints])

    @property
    def joint_names(self):
        return [j.name for j in self.joints]

    def fk(self, q):
        """末端 4×4 位姿(参考实现)。"""
        T = np.eye(4)
        for j, qi in zip(self.joints, q):
            T = T @ j.origin @ axis_rot(j.axis, qi)
        return T @ self.tip_offset

    def to_urdf(self) -> str:
        """导出只含运动学的单臂 URDF(link 名 ik_base、ik_link1..、ik_tip)。"""
        fmt = lambda v: " ".join(f"{float(x):.12g}" for x in v)  # noqa: E731
        out = [f'<?xml version="1.0"?>\n<robot name="{self.name}">', '  <link name="ik_base"/>']
        parent = "ik_base"
        for i, j in enumerate(self.joints):
            child = f"ik_link{i + 1}"
            out.append(f'  <link name="{child}"/>')
            out.append(f'  <joint name="{j.name}" type="revolute">\n'
                       f'    <parent link="{parent}"/><child link="{child}"/>\n'
                       f'    <origin xyz="{fmt(j.origin[:3, 3])}" rpy="{fmt(R_to_rpy(j.origin[:3, :3]))}"/>\n'
                       f'    <axis xyz="{fmt(j.axis)}"/>\n'
                       f'    <limit lower="{j.lower:.9g}" upper="{j.upper:.9g}" effort="100" velocity="{j.velocity:.9g}"/>\n'
                       f'  </joint>')
            parent = child
        out.append('  <link name="ik_tip"/>')
        out.append(f'  <joint name="ik_tip_joint" type="fixed">\n'
                   f'    <parent link="{parent}"/><child link="ik_tip"/>\n'
                   f'    <origin xyz="{fmt(self.tip_offset[:3, 3])}" rpy="{fmt(R_to_rpy(self.tip_offset[:3, :3]))}"/>\n'
                   f'  </joint>')
        out.append('</robot>\n')
        return "\n".join(out)


def _vec(s, default):
    return list(default) if s is None else [float(v) for v in s.split()]


def extract_chain(urdf_path: str, base: str, tip: str, name: str | None = None,
                  tip_xyz=None, tip_rpy_deg=None, continuous_limit=2 * math.pi) -> ArmChain:
    """从 URDF 文件抽出 base → tip 的运动链。"""
    root = ET.parse(urdf_path).getroot()
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    path, link = [], tip
    while link != base:
        j = by_child.get(link)
        if j is None:
            raise ValueError(f"{urdf_path}: 从 {tip} 往上找不到 {base}")
        path.append(j)
        link = j.find("parent").get("link")
    path.reverse()

    joints, acc = [], np.eye(4)
    for j in path:
        o = j.find("origin")
        T = np.eye(4)
        T[:3, :3] = rpy_to_R(*_vec(o.get("rpy") if o is not None else None, (0, 0, 0)))
        T[:3, 3] = _vec(o.get("xyz") if o is not None else None, (0, 0, 0))
        acc = acc @ T
        jt = j.get("type")
        if jt == "fixed":
            continue
        if jt not in ("revolute", "continuous"):
            raise ValueError(f"链上不支持的关节类型 {jt} ({j.get('name')})")
        ax = j.find("axis")
        axis = np.array(_vec(ax.get("xyz") if ax is not None else None, (1, 0, 0)))
        lim = j.find("limit")
        cont = jt == "continuous"
        lo = float(lim.get("lower", -continuous_limit)) if (lim is not None and not cont) else -continuous_limit
        hi = float(lim.get("upper", continuous_limit)) if (lim is not None and not cont) else continuous_limit
        vel = float(lim.get("velocity", 3.0)) if lim is not None else 3.0
        joints.append(ChainJoint(j.get("name"), acc, axis / np.linalg.norm(axis), lo, hi, vel, cont))
        acc = np.eye(4)

    tip_T = np.eye(4)
    tip_T[:3, :3] = rpy_to_R(*[math.radians(v) for v in (tip_rpy_deg or [0, 0, 0])])
    if tip_xyz is not None and len(tip_xyz) >= 3:
        tip_T[:3, 3] = tip_xyz[:3]
    return ArmChain(name or root.get("name", "arm"), base, tip, joints, acc @ tip_T, urdf_path,
                    {"tip_xyz": tip_xyz, "tip_rpy_deg": tip_rpy_deg})
