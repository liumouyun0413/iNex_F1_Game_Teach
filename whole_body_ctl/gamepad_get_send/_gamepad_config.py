#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gamepad_config.py
==================
gamepad_get_send 模块的 YAML 配置加载器。

从 ``gamepad_config.yaml`` 读取以下参数并暴露为模块级全局变量：
    - publisher : ROS2 话题名、发布频率、QoS 深度
    - joystick  : 设备索引、轮询频率、退出键
    - remap     : idle_code、优先级、轴阈值
    - button_map / axis_map / hat_map : 全量输入 → Int32 命令码 映射

设计意图
--------
1. 与 joy_control/_joy_state_config.py 保持同类风格，仅负责「配置层」，
   不依赖 pygame / ROS2，便于单元测试与替换。
2. 模块级全局变量在 load_gamepad_config() 调用后被覆盖，其他模块通过
   本模块的 getter 或直接引用其变量即可读取最新值。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml


# 本文件所在目录，用于定位默认 YAML
_THIS_DIR = Path(__file__).parent.resolve()
_DEFAULT_CONFIG = str(_THIS_DIR / "gamepad_config.yaml")


# ============================================================
#  模块级全局变量（由 load_gamepad_config 填充）
# ============================================================
# ROS2 发布器参数
# 是否启用“全量输入→Int32”转发（按键/轴/hat → whole_ctl）。生产环境由 gamepad_pose_ctl
# 独占 whole_ctl，故置 false 后本模块只做底盘 Twist；缺省 true 保留旧的全量调试转发行为。
PUB_ENABLED:          bool  = True
PUB_TOPIC:            str   = "/motion_ctl/whole_ctl"
PUB_HZ:               float = 50.0
PUB_ON_CHANGE:        bool  = True
PUB_QOS_DEPTH:        int   = 10

# 手柄读取参数
JOY_DEVICE_INDEX:     int   = 0
JOY_DEVICE_NAME:      str   = ""     # 手柄产品名子串（忽略大小写），不为空时优先按名字匹配
JOY_DEVICE_GUID:      str   = ""     # SDL2 GUID（精确匹配），不为空时优先级最高
JOY_DEVICE_PATH:      str   = ""     # Linux 固定设备路径（如 /dev/input/by-id/xxx）
JOY_HEADLESS:         bool  = False  # 无头环境（机器人部署）
JOY_POLL_HZ:          float = 100.0
EXIT_BUTTON_INDEX:    int   = -1

# 重映射策略
IDLE_CODE:            int   = 0
PRIORITY_BUTTON:      int   = 3
PRIORITY_HAT:         int   = 2
PRIORITY_AXIS:        int   = 1
AXIS_THRESHOLD:       float = 0.5

# 映射表
BUTTON_MAP:           Dict[int, int]                    = {}
AXIS_MAP:             Dict[int, Dict[str, int]]         = {}
HAT_MAP:              Dict[int, Dict[str, int]]         = {}

# TwistStamped 发布器参数
TWIST_TOPIC:          str   = "/move/ManualMoveCmd"
TWIST_FRAME_ID:       str   = "base_link"
TWIST_QOS_DEPTH:      int   = 10
TWIST_DEADZONE:       float = 0.08
# 底盘/手臂摇杆互斥门控按键：按住任一（LB=4/RB=5=tcp_jog 死人开关）则底盘发零，
# 摇杆让给手臂点动；空列表=不门控（底盘始终跟随摇杆）。
TWIST_GATE_BUTTONS:   List[int] = []
# 是否仅在数值变化时发布（True=变化驱动；False=按 PUB_HZ 持续发布）
# 底盘速度指令需要连续指令流（否则看门狗断流停车），故默认 False
TWIST_ON_CHANGE:      bool  = False
TWIST_SCALE:          Dict[str, float] = {
    "linear_x": 0.3, "linear_y": 0.3, "linear_z": 0.0,
    "angular_x": 0.0, "angular_y": 0.0, "angular_z": 0.5,
}
TWIST_AXIS_MAPPING:   Dict[str, int] = {
    "linear_x": 1, "linear_y": 0, "linear_z": -1,
    "angular_x": -1, "angular_y": -1, "angular_z": 3,
}
TWIST_INVERT:         Dict[str, bool] = {
    "linear_x": True, "linear_y": False, "linear_z": False,
    "angular_x": False, "angular_y": False, "angular_z": False,
}


__all__ = [
    # Int32 发布器
    "PUB_ENABLED",
    "PUB_TOPIC",
    "PUB_HZ",
    "PUB_ON_CHANGE",
    "PUB_QOS_DEPTH",
    # Twist 发布器
    "TWIST_TOPIC",
    "TWIST_FRAME_ID",
    "TWIST_QOS_DEPTH",
    "TWIST_DEADZONE",
    "TWIST_GATE_BUTTONS",
    "TWIST_ON_CHANGE",
    "TWIST_SCALE",
    "TWIST_AXIS_MAPPING",
    "TWIST_INVERT",
    # 手柄
    "JOY_DEVICE_INDEX",
    "JOY_DEVICE_NAME",
    "JOY_DEVICE_GUID",
    "JOY_DEVICE_PATH",
    "JOY_HEADLESS",
    "JOY_POLL_HZ",
    "EXIT_BUTTON_INDEX",
    # 重映射
    "IDLE_CODE",
    "PRIORITY_BUTTON",
    "PRIORITY_HAT",
    "PRIORITY_AXIS",
    "AXIS_THRESHOLD",
    "BUTTON_MAP",
    "AXIS_MAP",
    "HAT_MAP",
    # 接口
    "load_gamepad_config",
    "print_config_summary",
]


# ============================================================
#  加载入口
# ============================================================

def load_gamepad_config(config_path: Optional[str] = None) -> None:
    """
    加载手柄重映射配置，填充本模块的全局变量。

    Parameters
    ----------
    config_path : YAML 路径；为 None 时使用同目录默认 gamepad_config.yaml。

    Raises
    ------
    FileNotFoundError : 配置文件不存在。
    ValueError        : YAML 结构非法（键类型错误等）。
    """
    global PUB_ENABLED, PUB_TOPIC, PUB_HZ, PUB_ON_CHANGE, PUB_QOS_DEPTH
    global JOY_DEVICE_INDEX, JOY_DEVICE_NAME, JOY_DEVICE_GUID
    global JOY_DEVICE_PATH, JOY_HEADLESS
    global JOY_POLL_HZ, EXIT_BUTTON_INDEX
    global IDLE_CODE, PRIORITY_BUTTON, PRIORITY_HAT, PRIORITY_AXIS, AXIS_THRESHOLD
    global BUTTON_MAP, AXIS_MAP, HAT_MAP
    global TWIST_TOPIC, TWIST_FRAME_ID, TWIST_QOS_DEPTH
    global TWIST_DEADZONE, TWIST_SCALE, TWIST_AXIS_MAPPING, TWIST_INVERT
    global TWIST_ON_CHANGE, TWIST_GATE_BUTTONS

    path = config_path if config_path else _DEFAULT_CONFIG
    if not Path(path).is_file():
        raise FileNotFoundError(
            f"[load_gamepad_config] 配置文件不存在: {path}\n"
            f"请确认同目录下存在 gamepad_config.yaml，或通过 --config 指定。"
        )

    with open(path, "r", encoding="utf-8") as f:
        cfg: Dict[str, Any] = yaml.safe_load(f) or {}
    print(f"[load_gamepad_config] 已加载配置: {path}")

    # ── publisher ──
    pub_cfg = cfg.get("publisher", {}) or {}
    PUB_ENABLED   = bool(pub_cfg.get("enabled", True))
    PUB_TOPIC     = str(pub_cfg.get("topic", "/motion_ctl/whole_ctl"))
    PUB_HZ        = float(pub_cfg.get("publish_hz", 50.0))
    PUB_ON_CHANGE = bool(pub_cfg.get("publish_on_change", True))
    PUB_QOS_DEPTH = int(pub_cfg.get("qos_depth", 10))

    # ── joystick ──
    joy_cfg = cfg.get("joystick", {}) or {}
    JOY_DEVICE_INDEX  = int(joy_cfg.get("device_index", 0))
    # 名字 / GUID / 路径 允许 None 或空字符串，统一归一为 strip 后的字符串
    _name_raw = joy_cfg.get("device_name", "") or ""
    _guid_raw = joy_cfg.get("device_guid", "") or ""
    _path_raw = joy_cfg.get("device_path", "") or ""
    JOY_DEVICE_NAME   = str(_name_raw).strip()
    JOY_DEVICE_GUID   = str(_guid_raw).strip()
    JOY_DEVICE_PATH   = str(_path_raw).strip()
    JOY_HEADLESS      = bool(joy_cfg.get("headless", False))
    JOY_POLL_HZ       = float(joy_cfg.get("poll_hz", 100.0))
    EXIT_BUTTON_INDEX = int(joy_cfg.get("exit_button", -1))

    # ── remap 策略 ──
    remap_cfg = cfg.get("remap", {}) or {}
    IDLE_CODE      = int(remap_cfg.get("idle_code", 0))
    AXIS_THRESHOLD = float(remap_cfg.get("axis_threshold", 0.5))

    prio_cfg = remap_cfg.get("priority", {}) or {}
    PRIORITY_BUTTON = int(prio_cfg.get("button", 3))
    PRIORITY_HAT    = int(prio_cfg.get("hat", 2))
    PRIORITY_AXIS   = int(prio_cfg.get("axis", 1))

    # ── button_map: {int: int} ──
    raw_btn = cfg.get("button_map", {}) or {}
    BUTTON_MAP.clear()
    for k, v in raw_btn.items():
        try:
            BUTTON_MAP[int(k)] = int(v)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f"[load_gamepad_config] button_map 项非法: {k}={v} ({exc})"
            )

    # ── axis_map: {int: {'negative': int, 'positive': int,
    #                    'rest': float, 'deadzone': float}} ──
    # rest      : 轴静止时的基准值（默认 0.0，LT/RT 扳机通常为 -1.0）
    # deadzone  : 本轴专用阈值（默认为 AXIS_THRESHOLD）
    raw_axis = cfg.get("axis_map", {}) or {}
    AXIS_MAP.clear()
    for k, entry in raw_axis.items():
        if not isinstance(entry, dict):
            raise ValueError(
                f"[load_gamepad_config] axis_map[{k}] 应为 dict，实际: {type(entry)}"
            )
        parsed: Dict[str, float] = {}
        for dir_key in ("negative", "positive"):
            if dir_key in entry:
                parsed[dir_key] = int(entry[dir_key])
        if "rest" in entry:
            parsed["rest"] = float(entry["rest"])
        if "deadzone" in entry:
            parsed["deadzone"] = float(entry["deadzone"])
        AXIS_MAP[int(k)] = parsed

    # ── hat_map: {int: {'up': int, 'down': int, 'left': int, 'right': int, ...}} ──
    raw_hat = cfg.get("hat_map", {}) or {}
    HAT_MAP.clear()
    _VALID_HAT_DIRS = {
        "up", "down", "left", "right",
        "up_left", "up_right", "down_left", "down_right",
    }
    for k, entry in raw_hat.items():
        if not isinstance(entry, dict):
            raise ValueError(
                f"[load_gamepad_config] hat_map[{k}] 应为 dict，实际: {type(entry)}"
            )
        parsed = {}
        for dir_key, code in entry.items():
            if dir_key not in _VALID_HAT_DIRS:
                print(
                    f"[load_gamepad_config] 警告：hat_map[{k}] 未识别方向 "
                    f"'{dir_key}'（合法：{sorted(_VALID_HAT_DIRS)}），已跳过"
                )
                continue
            parsed[dir_key] = int(code)
        HAT_MAP[int(k)] = parsed

    # ── twist_publisher ──
    twist_cfg = cfg.get("twist_publisher", {}) or {}
    TWIST_TOPIC     = str(twist_cfg.get("topic", "/move/ManualMoveCmd"))
    TWIST_FRAME_ID  = str(twist_cfg.get("frame_id", "base_link"))
    TWIST_QOS_DEPTH = int(twist_cfg.get("qos_depth", 10))
    TWIST_DEADZONE  = float(twist_cfg.get("deadzone", 0.08))
    TWIST_ON_CHANGE = bool(twist_cfg.get("publish_on_change", False))
    TWIST_GATE_BUTTONS = [
        int(b) for b in (twist_cfg.get("gate_buttons", []) or [])
    ]

    # scale
    _TWIST_FIELDS = ["linear_x", "linear_y", "linear_z",
                     "angular_x", "angular_y", "angular_z"]
    scale_cfg = twist_cfg.get("scale", {}) or {}
    TWIST_SCALE.clear()
    for f in _TWIST_FIELDS:
        TWIST_SCALE[f] = float(scale_cfg.get(f, 0.0))

    # axis_mapping
    map_cfg = twist_cfg.get("axis_mapping", {}) or {}
    TWIST_AXIS_MAPPING.clear()
    for f in _TWIST_FIELDS:
        TWIST_AXIS_MAPPING[f] = int(map_cfg.get(f, -1))

    # invert
    inv_cfg = twist_cfg.get("invert", {}) or {}
    TWIST_INVERT.clear()
    for f in _TWIST_FIELDS:
        TWIST_INVERT[f] = bool(inv_cfg.get(f, False))


# ============================================================
#  调试辅助
# ============================================================

def print_config_summary() -> None:
    """打印当前配置摘要（用于启动时排查配置是否正确加载）。"""
    print("[GamepadConfig] ── 摘要 ──")
    print(f"  int32_pub : enabled={PUB_ENABLED}  topic={PUB_TOPIC}  hz={PUB_HZ}  "
          f"on_change={PUB_ON_CHANGE}  qos={PUB_QOS_DEPTH}")
    print(f"  twist_pub : topic={TWIST_TOPIC}  frame={TWIST_FRAME_ID}  "
          f"dz={TWIST_DEADZONE}  qos={TWIST_QOS_DEPTH}  on_change={TWIST_ON_CHANGE}  "
          f"gate_buttons={TWIST_GATE_BUTTONS}")
    print(f"  twist_scale : {TWIST_SCALE}")
    print(f"  twist_axes  : {TWIST_AXIS_MAPPING}")
    print(f"  twist_inv   : {TWIST_INVERT}")
    print(f"  joystick : idx={JOY_DEVICE_INDEX}  name={JOY_DEVICE_NAME!r}  "
          f"guid={JOY_DEVICE_GUID!r}  "
          f"path={JOY_DEVICE_PATH!r}  headless={JOY_HEADLESS}  "
          f"poll_hz={JOY_POLL_HZ}  exit_btn={EXIT_BUTTON_INDEX}")
    print(f"  remap    : idle={IDLE_CODE}  axis_thresh={AXIS_THRESHOLD}  "
          f"prio(b/h/a)={PRIORITY_BUTTON}/{PRIORITY_HAT}/{PRIORITY_AXIS}")
    print(f"  button_map ({len(BUTTON_MAP)}) : {BUTTON_MAP}")
    print(f"  axis_map   ({len(AXIS_MAP)})   : {AXIS_MAP}")
    print(f"  hat_map    ({len(HAT_MAP)})    : {HAT_MAP}")
