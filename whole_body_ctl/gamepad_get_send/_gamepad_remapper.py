#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gamepad_remapper.py
====================
将 GamepadState（全量按钮 / 轴 / Hat）重映射为单个 Int32 命令码。

映射策略（由 gamepad_config.yaml 提供）
--------------------------------------
1. button_map : 按钮 index → int 命令码；按钮为 1 时视为激活
2. axis_map   : 轴 index → {'negative', 'positive'} → int 命令码；
                |axis| >= AXIS_THRESHOLD 时视为激活，
                符号决定选择 negative 或 positive
3. hat_map    : hat index → {'up','down','left','right', 'up_left', ...} → int
                pygame Hat 值：up=(0,1), down=(0,-1), left=(-1,0), right=(1,0)

当同一帧内多个输入同时激活，按 PRIORITY_BUTTON / PRIORITY_HAT / PRIORITY_AXIS
比较类别优先级；同类别内按 map 插入顺序取第一个命中项。

若无任何激活输入，返回 IDLE_CODE。

设计意图
--------
- 纯函数式：remap(state) → int，无内部时序，方便被主循环 / 单元测试反复调用
- 与 _gamepad_reader 完全解耦：只依赖 GamepadState 数据结构与 gpc 配置
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Optional, Tuple

# 支持扁平化导入
sys.path.insert(0, str(Path(__file__).parent.resolve()))

import _gamepad_config as gpc  # noqa: E402
from _gamepad_reader import GamepadState  # noqa: E402


__all__ = ["GamepadRemapper", "remap_state"]


# ============================================================
#  Hat 方向解码
# ============================================================

def _hat_direction(dx: int, dy: int) -> Optional[str]:
    """
    将 pygame Hat 的 (dx, dy) 解码为方向字符串。

    pygame 约定：up=(0,1), down=(0,-1), left=(-1,0), right=(1,0)
    斜向组合返回 up_left / up_right / down_left / down_right。
    (0, 0) 返回 None。
    """
    if dx == 0 and dy == 0:
        return None
    if dx == 0 and dy > 0:
        return "up"
    if dx == 0 and dy < 0:
        return "down"
    if dx < 0 and dy == 0:
        return "left"
    if dx > 0 and dy == 0:
        return "right"
    if dx < 0 and dy > 0:
        return "up_left"
    if dx > 0 and dy > 0:
        return "up_right"
    if dx < 0 and dy < 0:
        return "down_left"
    if dx > 0 and dy < 0:
        return "down_right"
    return None


# ============================================================
#  单次映射（纯函数）
# ============================================================

def remap_state(state: GamepadState) -> Tuple[int, str]:
    """
    将手柄状态映射为 Int32 命令码。

    Returns
    -------
    (code, reason)
        code   : 目标 Int32 命令码；无激活输入时为 gpc.IDLE_CODE
        reason : 一句话调试原因（"button:0", "axis:1:negative", "hat:0:up",
                 "idle" 等），便于日志排查
    """
    if not state.connected:
        return gpc.IDLE_CODE, "disconnected"

    # ── 收集各类别的第一个命中项 ──
    button_hit: Optional[Tuple[int, str]] = None  # (code, reason)
    axis_hit:   Optional[Tuple[int, str]] = None
    hat_hit:    Optional[Tuple[int, str]] = None

    # 按钮：按 map 声明顺序遍历
    for btn_idx, code in gpc.BUTTON_MAP.items():
        if 0 <= btn_idx < len(state.buttons) and state.buttons[btn_idx] == 1:
            button_hit = (int(code), f"button:{btn_idx}")
            break

    # Hat：按 map 声明顺序遍历
    for hat_idx, dir_map in gpc.HAT_MAP.items():
        if not (0 <= hat_idx < len(state.hats)):
            continue
        dx, dy = state.hats[hat_idx]
        direction = _hat_direction(int(dx), int(dy))
        if direction is None:
            continue
        if direction in dir_map:
            hat_hit = (int(dir_map[direction]), f"hat:{hat_idx}:{direction}")
            break

    # 轴：按 map 声明顺序遍历，用 (val − rest) 的绝对值阈值 + 符号选择方向
    # rest 默认 0.0（摇杆），LT/RT 扳机需在 YAML 中设 rest: -1.0，
    # 否则静止时 val=-1 会被误判为 negative 方向持续激活
    default_thr = gpc.AXIS_THRESHOLD
    for axis_idx, dir_map in gpc.AXIS_MAP.items():
        if not (0 <= axis_idx < len(state.axes)):
            continue
        val = state.axes[axis_idx]
        rest = float(dir_map.get("rest", 0.0))
        thr  = float(dir_map.get("deadzone", default_thr))
        delta = val - rest
        if abs(delta) < thr:
            continue
        dir_key = "positive" if delta > 0 else "negative"
        if dir_key in dir_map:
            axis_hit = (int(dir_map[dir_key]), f"axis:{axis_idx}:{dir_key}")
            break

    # ── 按优先级从三类候选中挑选 ──
    candidates = []
    if button_hit is not None:
        candidates.append((gpc.PRIORITY_BUTTON, button_hit))
    if hat_hit is not None:
        candidates.append((gpc.PRIORITY_HAT, hat_hit))
    if axis_hit is not None:
        candidates.append((gpc.PRIORITY_AXIS, axis_hit))

    if not candidates:
        return gpc.IDLE_CODE, "idle"

    # 优先级高者胜出；等优先级时保持声明顺序（button > hat > axis）
    candidates.sort(key=lambda p: p[0], reverse=True)
    _, (code, reason) = candidates[0]
    return code, reason


# ============================================================
#  变化触发式包装（记录上一帧 code，便于 publish_on_change）
# ============================================================

class GamepadRemapper:
    """
    remap_state 的有状态包装：
      - 缓存上一帧输出 code
      - 提供 process(state) → (code, changed, reason) 接口
        changed=True 表示与上一帧相比命令码发生了变化
    """

    def __init__(self) -> None:
        # 初值设置为一个不可能的哨兵，保证第一次 process 一定 changed=True
        self._last_code: int = _SENTINEL_UNINIT
        self._last_reason: str = ""

    def process(self, state: GamepadState) -> Tuple[int, bool, str]:
        code, reason = remap_state(state)
        changed = (code != self._last_code)
        self._last_code = code
        self._last_reason = reason
        return code, changed, reason

    @property
    def last_code(self) -> int:
        """返回上一次 process 得到的 code。首次调用前返回 IDLE_CODE。"""
        if self._last_code == _SENTINEL_UNINIT:
            return gpc.IDLE_CODE
        return self._last_code

    @property
    def last_reason(self) -> str:
        return self._last_reason


# 哨兵值：Int32 下不太可能被 YAML 配置到的极端负值
_SENTINEL_UNINIT: int = -2**31
