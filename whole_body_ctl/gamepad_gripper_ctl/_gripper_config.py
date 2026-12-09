#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gripper_config.py
==================
gamepad_gripper_ctl 模块的 YAML 配置加载器（v4：双臂同步时间点动）。

职责：手柄 LT/RT 两根扳机轴 → 双臂夹爪同步开合命令
      （control_msgs/GripperCommand 发布到 /motion_ctl/gripper/{left,right}）。
LT 按住 = 双臂闭合，RT 按住 = 双臂张开，松开停住。
每次按下以实际夹爪状态反馈为起点做增量 jog。
只读 LT/RT 扳机、不读按键与摇杆，因此可与 gamepad_pose_ctl(A/B/X)、
gamepad_tcp_jog(摇杆) 同时运行而不语义重叠。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional

import yaml


_THIS_DIR = Path(__file__).parent.resolve()
_DEFAULT_CONFIG = str(_THIS_DIR / "gripper_config.yaml")


# ── ROS2 接口 ──
QOS_DEPTH: int = 10

# 扳机采样 / 发送频率（Hz）
POLL_HZ: float = 50.0

# ── 手柄设备（与 pose / tcp_jog 用同一物理手柄）──
JOY_DEVICE_INDEX: int = 0
JOY_DEVICE_NAME: str = ""
JOY_DEVICE_GUID: str = ""
JOY_DEVICE_PATH: str = ""
JOY_HEADLESS: bool = True

# ── 夹爪控制（v4：LT=双臂闭合, RT=双臂张开，时间点动）──
# 实测标定：LT=axis 2, RT=axis 5，静止 0.0、按下稳定 +1.0（正向）。
# position：0.0=完全张开，100.0=闭合（见 F1系统接口清单 3.7）。
GRIPPER_ENABLED: bool = True
GRIPPER_LEFT_AXIS: int = 2
GRIPPER_RIGHT_AXIS: int = 5
GRIPPER_PRESS_THR: float = 0.08
GRIPPER_RELEASE_THR: float = 0.03
GRIPPER_SEND_DEADBAND: float = 1.5
GRIPPER_MAX_EFFORT: float = 10.0
GRIPPER_OPEN_POS: float = 0.0
GRIPPER_CLOSE_POS: float = 100.0
GRIPPER_LEFT_TOPIC: str = "/motion_ctl/gripper/left"
GRIPPER_RIGHT_TOPIC: str = "/motion_ctl/gripper/right"
GRIPPER_LEFT_STATE_TOPIC: str = "/motion_ctl/gripper/left/state"
GRIPPER_RIGHT_STATE_TOPIC: str = "/motion_ctl/gripper/right/state"
# 点动速率（units/秒）。全行程 100 units，默认 50 → 2 秒走完全程。
GRIPPER_JOG_RATE: float = 50.0


__all__ = [
    "QOS_DEPTH", "POLL_HZ",
    "JOY_DEVICE_INDEX", "JOY_DEVICE_NAME", "JOY_DEVICE_GUID",
    "JOY_DEVICE_PATH", "JOY_HEADLESS",
    "GRIPPER_ENABLED", "GRIPPER_LEFT_AXIS", "GRIPPER_RIGHT_AXIS",
    "GRIPPER_PRESS_THR", "GRIPPER_RELEASE_THR", "GRIPPER_SEND_DEADBAND",
    "GRIPPER_MAX_EFFORT", "GRIPPER_OPEN_POS", "GRIPPER_CLOSE_POS",
    "GRIPPER_LEFT_TOPIC", "GRIPPER_RIGHT_TOPIC",
    "GRIPPER_LEFT_STATE_TOPIC", "GRIPPER_RIGHT_STATE_TOPIC",
    "GRIPPER_JOG_RATE",
    "load_gripper_config",
]


def load_gripper_config(config_path: Optional[str] = None) -> None:
    """加载 gripper_config.yaml，填充本模块的全局变量。"""
    global QOS_DEPTH, POLL_HZ
    global JOY_DEVICE_INDEX, JOY_DEVICE_NAME, JOY_DEVICE_GUID, JOY_DEVICE_PATH, JOY_HEADLESS
    global GRIPPER_ENABLED, GRIPPER_LEFT_AXIS, GRIPPER_RIGHT_AXIS
    global GRIPPER_PRESS_THR, GRIPPER_RELEASE_THR, GRIPPER_SEND_DEADBAND
    global GRIPPER_MAX_EFFORT, GRIPPER_OPEN_POS, GRIPPER_CLOSE_POS
    global GRIPPER_LEFT_TOPIC, GRIPPER_RIGHT_TOPIC
    global GRIPPER_LEFT_STATE_TOPIC, GRIPPER_RIGHT_STATE_TOPIC
    global GRIPPER_JOG_RATE

    path = config_path if config_path else _DEFAULT_CONFIG
    if not Path(path).is_file():
        raise FileNotFoundError(f"[load_gripper_config] 配置文件不存在: {path}")

    with open(path, "r", encoding="utf-8") as f:
        cfg: Dict[str, Any] = yaml.safe_load(f) or {}
    print(f"[load_gripper_config] 已加载配置: {path}")

    QOS_DEPTH = int(cfg.get("qos_depth", 10))
    POLL_HZ = float(cfg.get("poll_hz", 50.0))

    joy_cfg = cfg.get("joystick", {}) or {}
    JOY_DEVICE_INDEX = int(joy_cfg.get("device_index", 0))
    JOY_DEVICE_NAME = str(joy_cfg.get("device_name", "") or "").strip()
    JOY_DEVICE_GUID = str(joy_cfg.get("device_guid", "") or "").strip()
    JOY_DEVICE_PATH = str(joy_cfg.get("device_path", "") or "").strip()
    JOY_HEADLESS = bool(joy_cfg.get("headless", True))

    grip_cfg = cfg.get("gripper", {}) or {}
    GRIPPER_ENABLED = bool(grip_cfg.get("enabled", True))
    GRIPPER_LEFT_AXIS = int(grip_cfg.get("left_axis", 2))
    GRIPPER_RIGHT_AXIS = int(grip_cfg.get("right_axis", 5))
    GRIPPER_PRESS_THR = float(grip_cfg.get("press_threshold", 0.08))
    GRIPPER_RELEASE_THR = float(grip_cfg.get("release_threshold", 0.03))
    GRIPPER_SEND_DEADBAND = float(grip_cfg.get("send_deadband", 1.5))
    GRIPPER_MAX_EFFORT = float(grip_cfg.get("max_effort", 10.0))
    GRIPPER_OPEN_POS = float(grip_cfg.get("open_position", 0.0))
    GRIPPER_CLOSE_POS = float(grip_cfg.get("close_position", 100.0))
    GRIPPER_LEFT_TOPIC = str(grip_cfg.get("left_topic", "/motion_ctl/gripper/left"))
    GRIPPER_RIGHT_TOPIC = str(grip_cfg.get("right_topic", "/motion_ctl/gripper/right"))
    GRIPPER_LEFT_STATE_TOPIC = str(grip_cfg.get("left_state_topic", "/motion_ctl/gripper/left/state"))
    GRIPPER_RIGHT_STATE_TOPIC = str(grip_cfg.get("right_state_topic", "/motion_ctl/gripper/right/state"))
    GRIPPER_JOG_RATE = float(grip_cfg.get("jog_rate", 50.0))
