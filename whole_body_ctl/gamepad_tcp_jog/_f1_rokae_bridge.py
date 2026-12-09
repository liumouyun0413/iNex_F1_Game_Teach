#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 f1_rokae_teleop 的 f1_teleop 包（VR 遥操：Placo QP IK + iNex 双臂接口 + 质心保护）接入本进程。

f1_teleop 的基类在构造时会创建 PICO 客户端（XrClient → xrobotoolkit_sdk）。手柄点动不用 PICO，
所以在导入 f1_teleop.common 的其余模块之前，先用一个返回中性值的空实现顶替
f1_teleop.common.xr_client 模块：基类里所有按 PICO 接口取输入的逻辑（握把/扳机/按键/摇杆）都读到“未操作”。
"""

from __future__ import annotations

import importlib
import os
import sys
import time
import types

import numpy as np

# 控制器类所在模块：VR 遥操项目调整目录结构后在这里补一个候选即可
_CONTROLLER_MODULES = (
    "f1_teleop.hardware.f1_teleop_controller",
    "f1_teleop.f1_teleop_controller",
)


class NullXrClient:
    def get_pose_by_name(self, name: str) -> np.ndarray:
        return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

    def get_key_value_by_name(self, name: str) -> float:
        return 0.0

    def get_button_state_by_name(self, name: str) -> bool:
        return False

    def get_timestamp_ns(self) -> int:
        return time.monotonic_ns()

    def get_joystick_state(self, controller: str) -> list:
        return [0.0, 0.0]

    def close(self) -> None:
        pass


_attached = None


def attached():
    """attach() 的结果；须先调用 attach()。"""
    if _attached is None:
        raise RuntimeError("须先调用 _f1_rokae_bridge.attach(f1_rokae_teleop 目录)")
    return _attached


def attach(f1_dir: str):
    """返回 (F1RokaeTeleopController 类, load_config 函数)。"""
    global _attached
    f1_dir = os.path.abspath(os.path.expanduser(f1_dir))
    if not os.path.isdir(os.path.join(f1_dir, "f1_teleop")):
        raise RuntimeError(f"未找到 VR 遥操项目的 f1_teleop 包: {f1_dir}/f1_teleop（tcp_jog_config.yaml 的 "
                           "server.f1_rokae_teleop_dir 或环境变量 F1_ROKAE_TELEOP_DIR）")
    if f1_dir not in sys.path:
        sys.path.insert(0, f1_dir)

    importlib.import_module("f1_teleop.common")
    stub = types.ModuleType("f1_teleop.common.xr_client")
    stub.XrClient = NullXrClient
    sys.modules["f1_teleop.common.xr_client"] = stub

    from f1_teleop.config import load_config

    errors = []
    for name in _CONTROLLER_MODULES:
        try:
            module = importlib.import_module(name)
        except ModuleNotFoundError as exc:
            if exc.name != name:
                raise          # 模块存在但它的依赖缺失（如未 source iNex 工作区）：原样报出
            errors.append(name)
            continue
        base = importlib.import_module("f1_teleop.common.base_teleop_controller")
        if getattr(base, "XrClient", NullXrClient) is not NullXrClient:
            raise RuntimeError("f1_teleop 基类仍在使用 PICO 客户端，空实现未生效（f1_teleop 在本函数之前已被导入？）")
        _attached = (module.F1RokaeTeleopController, load_config)
        return _attached
    raise RuntimeError(f"在 {f1_dir} 中找不到 F1RokaeTeleopController（已尝试 {errors}）")
