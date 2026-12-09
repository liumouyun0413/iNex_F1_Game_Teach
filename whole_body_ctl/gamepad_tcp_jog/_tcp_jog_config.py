#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_tcp_jog_config.py
====================
gamepad_tcp_jog 手柄客户端（gamepad_tcp_jog_publisher.py）的 YAML 配置加载器。
服务端 tcp_frame_jog_node.py 直接读同一份 yaml 的 interface / cmd_timeout_s / server 段。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import yaml


_THIS_DIR = Path(__file__).parent.resolve()
_DEFAULT_CONFIG = str(_THIS_DIR / "tcp_jog_config.yaml")


# ── ROS2 接口话题 ──
JOG_TOPIC: Dict[str, str] = {
    "left": "/motion_ctl/left_arm/tcp_jog",
    "right": "/motion_ctl/right_arm/tcp_jog",
}
QOS_DEPTH: int = 10

# ── 手柄设备 ──
JOY_DEVICE_INDEX: int = 0
JOY_DEVICE_NAME: str = ""
JOY_DEVICE_GUID: str = ""
JOY_DEVICE_PATH: str = ""
JOY_HEADLESS: bool = False

DEADMAN_BUTTON: Dict[str, int] = {"left": 4, "right": 5}

AXIS_FORWARD_BACK: int = 1
AXIS_LEFT_RIGHT: int = 0
AXIS_UP_DOWN: int = 4
AXIS_YAW: int = 3

# hat(D-pad) index：手臂模式（按住死人开关）下 hat 左右 → roll、上下 → pitch
HAT_INDEX: int = 0

# invert 之后各量的正方向约定：前 / 左 / 上 / 向右滚 / 抬头 / 左转
INVERT_FORWARD_BACK: bool = True
INVERT_LEFT_RIGHT: bool = True
INVERT_UP_DOWN: bool = True
INVERT_YAW: bool = True
INVERT_ROLL: bool = False
INVERT_PITCH: bool = False

# 按臂 invert 覆盖：只写与全局 invert 不同的字段
INVERT_PER_ARM: Dict[str, Dict[str, bool]] = {"left": {}, "right": {}}

# 操作语义 → 点动坐标系的轴 (轴下标 0/1/2, 符号)。默认按 jog_frame: base（base_link：+X 前、+Y 左、+Z 上）。
JOG_AXIS_MAP: Dict[str, Tuple[int, float]] = {
    "forward": (0, 1.0), "left": (1, 1.0), "up": (2, 1.0),
    "roll": (0, 1.0), "pitch": (1, -1.0), "yaw": (2, 1.0),
}

DEADZONE: float = 0.20
# 主轴锁定：同一物理摇杆的两轴只保留幅度最大的那个，消除串扰
AXIS_LOCK: bool = True

SPEED_MM_S: Dict[str, float] = {"forward_back": 60.0, "left_right": 60.0, "up_down": 60.0}
SPEED_DEG_S: Dict[str, float] = {"yaw": 30.0, "roll": 30.0, "pitch": 30.0}
PUB_HZ_GAMEPAD: float = 20.0


__all__ = [
    "JOG_TOPIC", "QOS_DEPTH",
    "JOY_DEVICE_INDEX", "JOY_DEVICE_NAME", "JOY_DEVICE_GUID", "JOY_DEVICE_PATH", "JOY_HEADLESS",
    "DEADMAN_BUTTON",
    "AXIS_FORWARD_BACK", "AXIS_LEFT_RIGHT", "AXIS_UP_DOWN", "AXIS_YAW",
    "HAT_INDEX",
    "INVERT_FORWARD_BACK", "INVERT_LEFT_RIGHT", "INVERT_UP_DOWN", "INVERT_YAW",
    "INVERT_ROLL", "INVERT_PITCH",
    "INVERT_PER_ARM", "JOG_AXIS_MAP",
    "DEADZONE", "AXIS_LOCK", "SPEED_MM_S", "SPEED_DEG_S", "PUB_HZ_GAMEPAD",
    "load_tcp_jog_config",
]


def _parse_axis(spec: Any, key: str) -> Tuple[int, float]:
    """"+z" / "-y" / "x" → (轴下标, 符号)。"""
    text = str(spec).strip().lower()
    sign = -1.0 if text.startswith("-") else 1.0
    axis = text.lstrip("+-")
    if axis not in ("x", "y", "z"):
        raise ValueError(f"[load_tcp_jog_config] jog_axis_map.{key} = {spec!r} 非法，应为 +x/-x/+y/-y/+z/-z")
    return "xyz".index(axis), sign


def load_tcp_jog_config(config_path: Optional[str] = None) -> None:
    """加载 tcp_jog_config.yaml，填充本模块的全局变量。"""
    global JOG_TOPIC, QOS_DEPTH
    global JOY_DEVICE_INDEX, JOY_DEVICE_NAME, JOY_DEVICE_GUID, JOY_DEVICE_PATH, JOY_HEADLESS
    global DEADMAN_BUTTON
    global AXIS_FORWARD_BACK, AXIS_LEFT_RIGHT, AXIS_UP_DOWN, AXIS_YAW
    global HAT_INDEX
    global INVERT_FORWARD_BACK, INVERT_LEFT_RIGHT, INVERT_UP_DOWN, INVERT_YAW
    global INVERT_ROLL, INVERT_PITCH
    global INVERT_PER_ARM, JOG_AXIS_MAP
    global DEADZONE, AXIS_LOCK, SPEED_MM_S, SPEED_DEG_S, PUB_HZ_GAMEPAD

    path = config_path if config_path else _DEFAULT_CONFIG
    if not Path(path).is_file():
        raise FileNotFoundError(f"[load_tcp_jog_config] 配置文件不存在: {path}")

    with open(path, "r", encoding="utf-8") as f:
        cfg: Dict[str, Any] = yaml.safe_load(f) or {}
    print(f"[load_tcp_jog_config] 已加载配置: {path}")

    iface_cfg = cfg.get("interface", {}) or {}
    for arm in ("left", "right"):
        arm_cfg = iface_cfg.get(arm, {}) or {}
        JOG_TOPIC[arm] = str(arm_cfg.get("jog_topic", JOG_TOPIC[arm]))

    QOS_DEPTH = int(cfg.get("qos_depth", 10))

    joy_cfg = cfg.get("joystick", {}) or {}
    JOY_DEVICE_INDEX = int(joy_cfg.get("device_index", 0))
    JOY_DEVICE_NAME = str(joy_cfg.get("device_name", "") or "").strip()
    JOY_DEVICE_GUID = str(joy_cfg.get("device_guid", "") or "").strip()
    JOY_DEVICE_PATH = str(joy_cfg.get("device_path", "") or "").strip()
    JOY_HEADLESS = bool(joy_cfg.get("headless", False))

    deadman_cfg = cfg.get("deadman", {}) or {}
    DEADMAN_BUTTON = {
        "left": int(deadman_cfg.get("left_button", 4)),
        "right": int(deadman_cfg.get("right_button", 5)),
    }

    axis_cfg = cfg.get("axis_mapping", {}) or {}
    AXIS_FORWARD_BACK = int(axis_cfg.get("forward_back", 1))
    AXIS_LEFT_RIGHT = int(axis_cfg.get("left_right", 0))
    AXIS_UP_DOWN = int(axis_cfg.get("up_down", 4))
    AXIS_YAW = int(axis_cfg.get("yaw", 3))

    HAT_INDEX = int(cfg.get("hat_index", 0))

    invert_cfg = cfg.get("invert", {}) or {}
    INVERT_FORWARD_BACK = bool(invert_cfg.get("forward_back", True))
    INVERT_LEFT_RIGHT = bool(invert_cfg.get("left_right", True))
    INVERT_UP_DOWN = bool(invert_cfg.get("up_down", True))
    INVERT_YAW = bool(invert_cfg.get("yaw", True))
    INVERT_ROLL = bool(invert_cfg.get("roll", False))
    INVERT_PITCH = bool(invert_cfg.get("pitch", False))

    ipa_cfg = cfg.get("invert_per_arm", {}) or {}
    INVERT_PER_ARM = {
        arm: {str(k): bool(v) for k, v in (ipa_cfg.get(arm, {}) or {}).items()}
        for arm in ("left", "right")
    }

    for key, spec in (cfg.get("jog_axis_map", {}) or {}).items():
        if key not in JOG_AXIS_MAP:
            raise ValueError(f"[load_tcp_jog_config] jog_axis_map 未知项 {key!r}，可用: {sorted(JOG_AXIS_MAP)}")
        JOG_AXIS_MAP[key] = _parse_axis(spec, key)

    DEADZONE = float(cfg.get("deadzone", 0.20))
    AXIS_LOCK = bool(cfg.get("axis_lock", True))

    speed_cfg = cfg.get("speed_mm_s", {}) or {}
    SPEED_MM_S = {
        "forward_back": float(speed_cfg.get("forward_back", 60.0)),
        "left_right": float(speed_cfg.get("left_right", 60.0)),
        "up_down": float(speed_cfg.get("up_down", 60.0)),
    }
    speed_deg_cfg = cfg.get("speed_deg_s", {}) or {}
    SPEED_DEG_S = {
        "yaw": float(speed_deg_cfg.get("yaw", 30.0)),
        "roll": float(speed_deg_cfg.get("roll", 30.0)),
        "pitch": float(speed_deg_cfg.get("pitch", 30.0)),
    }

    PUB_HZ_GAMEPAD = float(cfg.get("publish_hz_gamepad", 20.0))
