# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
"""poinsot:主从异构遥操作逆解(URDF 自动标定,不需要示教)。"""
from .arm_model import ArmModel, FastArm
from .geometry import base_R
from .pose_ik import PoseIK, L_mu_for
from .shape_ref import ShapeRef
from .teleop import Poinsot, PoinsotConfig
from .urdf import ArmChain, extract_chain
from .wrist_map import WristMap
from .config import HAND_FRAME, arm_from_config, load_config, save_config

__version__ = "0.1.0"


def load_arm(urdf_path, base, tip, mount_rpy_deg=None, **kw) -> ArmModel:
    """从 URDF 抽链并建模:load_arm("arm.urdf", "base_link", "link7", mount_rpy_deg=(0, 0, 0))。"""
    return ArmModel(extract_chain(urdf_path, base, tip, **kw), base_R(mount_rpy_deg))


__all__ = ["ArmModel", "FastArm", "ArmChain", "extract_chain", "load_arm", "base_R", "PoseIK", "L_mu_for",
           "ShapeRef", "WristMap", "Poinsot", "PoinsotConfig", "arm_from_config",
           "load_config", "save_config", "HAND_FRAME", "__version__"]
