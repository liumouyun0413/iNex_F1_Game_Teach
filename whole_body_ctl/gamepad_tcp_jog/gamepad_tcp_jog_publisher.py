#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gamepad_tcp_jog_publisher.py
==============================
ROS2 接口 /motion_ctl/{left,right}_arm/tcp_jog 的一个"客户端"（珞石 F1 版）：
读取手柄摇杆，把摇杆速度转换为点动坐标系（默认整机 base_link）下的 geometry_msgs/Twist 并发布。

本文件本身不直接控制机械臂，逆解（Placo QP）、下发和安全限位在
tcp_frame_jog_node.py（服务端）中完成，两者需同时运行（见 start_tcp_jog.sh）。

按键映射（默认，GAMESIR）
--------------------------
    LB（按住） → 死人开关：左臂点动使能
    RB（按住） → 死人开关：右臂点动使能（LB+RB 同时按住 = 双臂一起动）
    左摇杆 Y   → 前后（base_link X）
    左摇杆 X   → 左右（base_link Y）
    右摇杆 Y   → 上下（base_link Z）
    右摇杆 X   → 偏航 yaw（绕 base_link Z）
    hat 左右   → 横滚 roll（绕 base_link X）
    hat 上下   → 俯仰 pitch（绕 base_link Y）

    各语义对应点动坐标系的哪根轴由 tcp_jog_config.yaml 的 jog_axis_map 决定；
    点动坐标系本身（base / tool）由服务端的 server.jog_frame 决定。
    手柄只有4摇杆轴+1对扳机，不足以直接表达6自由度，故用 hat(D-pad) 补足 roll/pitch（定速）。

串扰抑制（axis_lock，默认开启）
------------------------------
    模拟摇杆很难推得绝对正，垂直轴常有残余读数。为避免“推一个方向却两方向联动”，
    左摇杆(前后/左右)、右摇杆(上下z/偏航rz)各自只保留幅度
    最大的轴、另一轴清零，并配合 deadzone=0.20 过滤静止漂移。主轴锁定只作用于物理
    摇杆对；hat 是离散十字键无需锁定。可在 tcp_jog_config.yaml 关闭/调参。
"""

from __future__ import annotations

import argparse
import glob
import sys
import time
from pathlib import Path

_THIS_DIR = Path(__file__).parent.resolve()
_GAMEPAD_GET_SEND_DIR = _THIS_DIR.parent / "gamepad_get_send"
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_GAMEPAD_GET_SEND_DIR))

import _tcp_jog_config as cfg  # noqa: E402
from _gamepad_reader import GamepadReader, GamepadState  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402


__all__ = ["main", "GamepadTcpJogPublisher"]


def resolve_device_path(pattern: str) -> str:
    """joystick.device_path 含通配符时，等到恰好匹配一个设备再返回它的完整路径。

    ms-thor 内核日志显示接收器的输入设备会整体消失再出现（推断是手柄休眠/关机所致），所以启动时可能还不存在。
    返回的固定路径交给 GamepadReader：它据此判断手柄掉线（路径消失 → 停发）和重新上线。"""
    if not glob.has_magic(pattern):
        return pattern
    last_note = 0.0
    while True:
        # 同一接收器还有一个 *-event-joystick（evdev 节点），这里要的是 js 节点
        found = sorted(p for p in glob.glob(pattern) if not p.endswith("-event-joystick"))
        if len(found) == 1:
            print(f"[gamepad_tcp_jog] 手柄接收器: {found[0]}", flush=True)
            return found[0]
        if time.monotonic() - last_note > 10.0:
            last_note = time.monotonic()
            reason = "未找到，请确认接收器已插好并按手柄 HOME 键开机/唤醒" if not found else f"匹配到多个 {found}，请在 tcp_jog_config.yaml 写完整路径"
            print(f"[gamepad_tcp_jog] 等待手柄设备 {pattern!r}：{reason}", flush=True)
        time.sleep(1.0)


class GamepadTcpJogPublisher(Node):
    def __init__(self) -> None:
        super().__init__("gamepad_tcp_jog_publisher")

        self._pub = {
            arm: self.create_publisher(Twist, cfg.JOG_TOPIC[arm], cfg.QOS_DEPTH)
            for arm in ("left", "right")
        }
        self._was_active = {"left": False, "right": False}

        self._reader = GamepadReader(
            device_index=cfg.JOY_DEVICE_INDEX,
            device_name=cfg.JOY_DEVICE_NAME,
            device_guid=cfg.JOY_DEVICE_GUID,
            device_path=cfg.JOY_DEVICE_PATH,
            headless=cfg.JOY_HEADLESS,
        )
        self._reader.start()

        dt = 1.0 / max(cfg.PUB_HZ_GAMEPAD, 1.0)
        self._timer = self.create_timer(dt, self._on_timer)

        self.get_logger().info(
            f"gamepad_tcp_jog_publisher 已启动: jog_topic={cfg.JOG_TOPIC} "
            f"hz={cfg.PUB_HZ_GAMEPAD} deadman={cfg.DEADMAN_BUTTON} "
            f"hat_index={cfg.HAT_INDEX}(左右=roll/上下=pitch) "
            f"deadzone={cfg.DEADZONE} axis_lock={cfg.AXIS_LOCK} "
            f"invert_per_arm={cfg.INVERT_PER_ARM} jog_axis_map={cfg.JOG_AXIS_MAP}"
        )

    def _axis_val(self, state: GamepadState, idx: int) -> float:
        if idx < 0 or idx >= len(state.axes):
            return 0.0
        v = state.axes[idx]
        return 0.0 if abs(v) < cfg.DEADZONE else v

    @staticmethod
    def _btn_held(state: GamepadState, idx: int) -> bool:
        """按钮处于按下态（越界/负索引安全返回 False）。"""
        return (
            state.connected
            and 0 <= idx < len(state.buttons)
            and state.buttons[idx] == 1
        )

    @staticmethod
    def _inv(arm: str, field: str) -> bool:
        """invert 开关：优先 invert_per_arm 的按臂覆盖，未写则回退全局 INVERT_*。"""
        override = cfg.INVERT_PER_ARM.get(arm, {}).get(field)
        if override is not None:
            return bool(override)
        return bool(getattr(cfg, "INVERT_" + field.upper()))

    @staticmethod
    def _dominant_lock(a: float, b: float) -> tuple[float, float]:
        """同一物理摇杆的两轴中只保留幅度最大的那个（相等时保留 a），另一个清零。
        用于消除模拟摇杆串扰：想推一个方向时，垂直轴的残余读数不再造成联动。"""
        if abs(a) >= abs(b):
            return a, 0.0
        return 0.0, b

    def _on_timer(self) -> None:
        state = self._reader.get_state()
        for arm in ("left", "right"):
            self._process_arm(arm, state)

    def _process_arm(self, arm: str, state: GamepadState) -> None:
        btn_idx = cfg.DEADMAN_BUTTON[arm]
        active = self._btn_held(state, btn_idx)

        if not active:
            if self._was_active[arm]:
                # 松开死人开关的瞬间显式发送一次零速度，尽快停止（不必等服务端看门狗超时）
                self._pub[arm].publish(Twist())
                self._was_active[arm] = False
            return
        self._was_active[arm] = True

        # ── 读物理摇杆原始值（已过死区）──
        v_fwd = self._axis_val(state, cfg.AXIS_FORWARD_BACK)   # 左摇杆 Y
        v_lr = self._axis_val(state, cfg.AXIS_LEFT_RIGHT)      # 左摇杆 X
        v_ry = self._axis_val(state, cfg.AXIS_UP_DOWN)         # 右摇杆 Y（物理）
        v_rx = self._axis_val(state, cfg.AXIS_YAW)             # 右摇杆 X（物理）

        # ── 主轴锁定：消除模拟摇杆串扰（作用于物理摇杆对，与换挡语义无关）──
        # 左摇杆(前后x / 左右y)、右摇杆(RY / RX) 各自只保留幅度最大的轴，另一个清零。
        if cfg.AXIS_LOCK:
            v_fwd, v_lr = self._dominant_lock(v_fwd, v_lr)
            v_ry, v_rx = self._dominant_lock(v_ry, v_rx)

        # ── hat(D-pad) → roll(左右)/pitch(上下)：离散十字键(±1)，定速 jog；本函数仅在死人开关按住时执行 ──
        hat_dx, hat_dy = 0, 0
        if 0 <= cfg.HAT_INDEX < len(state.hats):
            hat_dx, hat_dy = state.hats[cfg.HAT_INDEX]
        if self._inv(arm, "roll"):
            hat_dx = -hat_dx
        if self._inv(arm, "pitch"):
            hat_dy = -hat_dy
        roll = hat_dx * cfg.SPEED_DEG_S["roll"]
        pitch = hat_dy * cfg.SPEED_DEG_S["pitch"]

        # ── 右摇杆固定语义：Y → 上下，X → 偏航 yaw ──
        if self._inv(arm, "up_down"):
            v_ry = -v_ry
        if self._inv(arm, "yaw"):
            v_rx = -v_rx
        z = v_ry * cfg.SPEED_MM_S["up_down"]
        yaw = v_rx * cfg.SPEED_DEG_S["yaw"]

        if self._inv(arm, "forward_back"):
            v_fwd = -v_fwd
        if self._inv(arm, "left_right"):
            v_lr = -v_lr

        # ── 操作语义（前/左/上、向右滚/抬头/左转）→ 点动坐标系各轴（jog_axis_map）──
        intents = {
            "forward": v_fwd * cfg.SPEED_MM_S["forward_back"],
            "left": v_lr * cfg.SPEED_MM_S["left_right"],
            "up": z,
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
        }
        lin = [0.0, 0.0, 0.0]
        ang = [0.0, 0.0, 0.0]
        for key, value in intents.items():
            axis, sign = cfg.JOG_AXIS_MAP[key]
            (lin if key in ("forward", "left", "up") else ang)[axis] += sign * value

        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = lin
        msg.angular.x, msg.angular.y, msg.angular.z = ang
        self._pub[arm].publish(msg)

    def destroy(self) -> None:
        try:
            self._reader.stop()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="手柄 -> 双臂末端点动 Twist 客户端")
    parser.add_argument("--config", default=None, help="tcp_jog_config.yaml 路径")
    args = parser.parse_args()

    cfg.load_tcp_jog_config(args.config)
    cfg.JOY_DEVICE_PATH = resolve_device_path(cfg.JOY_DEVICE_PATH)

    rclpy.init()
    node = GamepadTcpJogPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

