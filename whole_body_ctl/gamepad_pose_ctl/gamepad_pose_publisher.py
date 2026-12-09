#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gamepad_pose_publisher.py
=========================
手柄 A/B/X/Y 按键 → /motion_ctl/whole_ctl (std_msgs/Int32) 的姿态触发客户端（珞石 F1 版）。

按下按键（上升沿）发布对应的 Int32 命令码，由点动服务端
gamepad_tcp_jog/tcp_frame_jog_node.py 里的姿态执行器（pose_executor.py）执行
pose_targets.yaml 里的姿态。只读按键、不读摇杆，因此可与 gamepad_tcp_jog 同时运行：
    - 本项目 ：A/B/X/Y       → 一键姿态
    - tcp_jog：LB + 摇杆      → TCP 系点动

按键映射（默认，GAMESIR）
------------------------
    A(idx0) → pose_1 (Int32=1)
    B(idx1) → pose_2 (Int32=2)
    X(idx2) → pose_3 (Int32=3)

夹爪 LT/RT 扳机控制已拆分到独立节点 gamepad_gripper_ctl/（比例开合），本节点不再涉及。

安全提醒：姿态运动期间服务端会挂起点动；常驻后误按按键会真的动双臂，触发前确认周围安全。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_THIS_DIR = Path(__file__).parent.resolve()
_GAMEPAD_GET_SEND_DIR = _THIS_DIR.parent / "gamepad_get_send"
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_GAMEPAD_GET_SEND_DIR))

import _pose_config as cfg  # noqa: E402
from _gamepad_reader import GamepadReader, GamepadState  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Int32  # noqa: E402


__all__ = ["main", "GamepadPosePublisher"]


class GamepadPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__("gamepad_pose_publisher")

        self._pub = self.create_publisher(Int32, cfg.POSE_TOPIC, cfg.QOS_DEPTH)

        self._reader = GamepadReader(
            device_index=cfg.JOY_DEVICE_INDEX,
            device_name=cfg.JOY_DEVICE_NAME,
            device_guid=cfg.JOY_DEVICE_GUID,
            device_path=cfg.JOY_DEVICE_PATH,
            headless=cfg.JOY_HEADLESS,
        )
        self._reader.start()

        # 上一帧按键状态，用于上升沿检测（按一下只发一次）
        self._prev = {}

        dt = 1.0 / max(cfg.POLL_HZ, 1.0)
        self._timer = self.create_timer(dt, self._on_timer)

        self.get_logger().info(
            f"gamepad_pose_publisher 已启动: topic={cfg.POSE_TOPIC} "
            f"button_pose_map={cfg.BUTTON_POSE_MAP} hz={cfg.POLL_HZ}"
        )

    def _on_timer(self) -> None:
        state: GamepadState = self._reader.get_state()
        if not state.connected:
            self._prev.clear()
            return

        # 遍历全部按键做上升沿检测：命中映射→发布姿态码；未映射→打印 idx 便于校准
        for idx in range(len(state.buttons)):
            now = state.buttons[idx]
            prev = self._prev.get(idx, 0)
            if prev == 0 and now == 1:
                code = cfg.BUTTON_POSE_MAP.get(idx)
                if code is not None:
                    msg = Int32()
                    msg.data = int(code)
                    self._pub.publish(msg)
                    self.get_logger().info(
                        f"按键 idx={idx} 按下 → 发布 {cfg.POSE_TOPIC} = {code} (pose_{code})"
                    )
                else:
                    self.get_logger().info(
                        f"未映射按键 idx={idx}（如需绑定姿态，改 pose_config.yaml 的 button_pose_map）"
                    )
            self._prev[idx] = now

    def destroy(self) -> None:
        try:
            self._reader.stop()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="手柄 A/B/X -> 姿态命令 Int32 客户端")
    parser.add_argument("--config", default=None, help="pose_config.yaml 路径")
    args = parser.parse_args()

    cfg.load_pose_config(args.config)

    rclpy.init()
    node = GamepadPosePublisher()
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
