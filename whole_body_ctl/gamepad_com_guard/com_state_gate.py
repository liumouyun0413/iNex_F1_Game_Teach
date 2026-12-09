#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
质心状态门控（底盘 / 腰部触发器用）。

点动服务端（gamepad_tcp_jog/tcp_frame_jog_node.py）是质心保护的唯一判定方，把状态发到
com_guard_config.yaml 的 state_topic（std_msgs/String：OK / WARN / STOP / DISABLED）。
触发器进程用本类订阅该状态，决定某个动作此刻能不能发：

    OK / DISABLED → 全部放行
    WARN          → 只放行使质心回收的动作（腰部下降）；底盘、腰部上升不放行
    STOP          → 全部不放行
    未知（超时没收到）→ 按 gate.allow_when_unknown
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Optional, Tuple

import yaml

_DEFAULT_CONFIG = Path(__file__).parent.resolve() / "com_guard_config.yaml"

UNKNOWN = "UNKNOWN"


class ComStateGate:
    def __init__(self, node, config_path: Optional[str] = None) -> None:
        with open(config_path or _DEFAULT_CONFIG, "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        gate = raw.get("gate") or {}
        self.enabled = bool(gate.get("enable", True))
        self._stale_sec = float(gate.get("stale_sec", 0.5))
        self._allow_unknown = bool(gate.get("allow_when_unknown", False))
        self._state = UNKNOWN
        self._stamp = 0.0
        if self.enabled:
            from std_msgs.msg import String
            node.create_subscription(String, str(raw.get("state_topic", "/gamepad/com_guard_state")), self._on_state, 10)

    def _on_state(self, msg) -> None:
        self._state = str(msg.data)
        self._stamp = time.monotonic()

    @property
    def state(self) -> str:
        if self._stamp == 0.0 or time.monotonic() - self._stamp > self._stale_sec:
            return UNKNOWN
        return self._state

    def check(self, recovers_com: bool = False) -> Tuple[bool, str]:
        """返回 (是否放行, 当前状态)。recovers_com=True 表示该动作会回收质心（WARN 时仍放行）。"""
        if not self.enabled:
            return True, "DISABLED"
        state = self.state
        if state in ("OK", "DISABLED"):
            return True, state
        if state == "WARN":
            return recovers_com, state
        if state == UNKNOWN:
            return self._allow_unknown, state
        return False, state
