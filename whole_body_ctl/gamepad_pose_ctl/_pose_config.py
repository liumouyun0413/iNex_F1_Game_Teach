#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_pose_config.py
===============
gamepad_pose_ctl 模块的 YAML 配置加载器（风格与 gamepad_tcp_jog/_tcp_jog_config.py 一致）。

职责：手柄 A/B/X 按键 → /motion_ctl/whole_ctl (std_msgs/Int32) 的姿态命令码。
只读按键、不读摇杆，因此可与 gamepad_tcp_jog 同时运行而不语义重叠。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional

import yaml


_THIS_DIR = Path(__file__).parent.resolve()
_DEFAULT_CONFIG = str(_THIS_DIR / "pose_config.yaml")


# ── ROS2 接口 ──
POSE_TOPIC: str = "/motion_ctl/whole_ctl"
QOS_DEPTH: int = 10

# 按键边沿检测频率（Hz）
POLL_HZ: float = 50.0

# ── 手柄设备（与 tcp_jog 用同一物理手柄） ──
JOY_DEVICE_INDEX: int = 0
JOY_DEVICE_NAME: str = ""
JOY_DEVICE_GUID: str = ""
JOY_DEVICE_PATH: str = ""
JOY_HEADLESS: bool = True

# ── 按键 → 姿态命令码（Int32）──
# GAMESIR SDL2 常见布局：A=0, B=1, X=2, Y=3, LB=4, RB=5
# 命令码需与 whole_body_config.ini 的 [pose_N] 对应
BUTTON_POSE_MAP: Dict[int, int] = {0: 1, 1: 2, 2: 3}


__all__ = [
    "POSE_TOPIC", "QOS_DEPTH", "POLL_HZ",
    "JOY_DEVICE_INDEX", "JOY_DEVICE_NAME", "JOY_DEVICE_GUID",
    "JOY_DEVICE_PATH", "JOY_HEADLESS",
    "BUTTON_POSE_MAP",
    "load_pose_config",
]


def load_pose_config(config_path: Optional[str] = None) -> None:
    """加载 pose_config.yaml，填充本模块的全局变量。"""
    global POSE_TOPIC, QOS_DEPTH, POLL_HZ
    global JOY_DEVICE_INDEX, JOY_DEVICE_NAME, JOY_DEVICE_GUID, JOY_DEVICE_PATH, JOY_HEADLESS
    global BUTTON_POSE_MAP

    path = config_path if config_path else _DEFAULT_CONFIG
    if not Path(path).is_file():
        raise FileNotFoundError(f"[load_pose_config] 配置文件不存在: {path}")

    with open(path, "r", encoding="utf-8") as f:
        cfg: Dict[str, Any] = yaml.safe_load(f) or {}
    print(f"[load_pose_config] 已加载配置: {path}")

    POSE_TOPIC = str(cfg.get("topic", "/motion_ctl/whole_ctl"))
    QOS_DEPTH = int(cfg.get("qos_depth", 10))
    POLL_HZ = float(cfg.get("poll_hz", 50.0))

    joy_cfg = cfg.get("joystick", {}) or {}
    JOY_DEVICE_INDEX = int(joy_cfg.get("device_index", 0))
    JOY_DEVICE_NAME = str(joy_cfg.get("device_name", "") or "").strip()
    JOY_DEVICE_GUID = str(joy_cfg.get("device_guid", "") or "").strip()
    JOY_DEVICE_PATH = str(joy_cfg.get("device_path", "") or "").strip()
    JOY_HEADLESS = bool(joy_cfg.get("headless", True))

    btn_cfg = cfg.get("button_pose_map", {}) or {}
    BUTTON_POSE_MAP = {}
    for k, v in btn_cfg.items():
        BUTTON_POSE_MAP[int(k)] = int(v)
