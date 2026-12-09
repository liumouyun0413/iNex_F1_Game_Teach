#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gamepad_gripper_publisher.py  (v4 — 双臂同步时间点动)
=====================================================
手柄 LT/RT 数字扳机 → 双臂夹爪同步比例开合。

映射
----
    · LT 按住 → 双臂夹爪以 jog_rate 速率 **闭合**（position 朝 close_position 走）
    · RT 按住 → 双臂夹爪以 jog_rate 速率 **张开**（position 朝 open_position 走）
    · 松开    → 立即停住，保持当前 position
    · LT/RT 同时按 → 互斥，不动作

增量起点
--------
    每次「松开→再按」时，jog 的起始位置取 **实际夹爪状态反馈**
    （/motion_ctl/gripper/{left,right}/state 的 JointState.position[0]），
    而非上一次命令值。若状态话题不可用，则退回上次已发送的 position。
    这样即使夹爪因物体阻挡未到位，下一次按仍从真实位置继续。

命令范围
--------
    position = 开口度百分比。珞石 F1（iNex 驱动内置夹爪组件）：100=完全张开，0=完全闭合，
    由 gripper_config.yaml 的 open_position / close_position 指定（天机版相反）。

兼容
----
    仍只读 LT(axis2)/RT(axis5) 两根扳机轴，不读按键/摇杆，
    可与 gamepad_pose_ctl(A/B/X/Y)、gamepad_tcp_jog(摇杆+LB) 同手柄并存。

前提：夹爪初始化（/inex/init_gripper）由点动服务端 gamepad_tcp_jog 启动时完成。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_THIS_DIR = Path(__file__).parent.resolve()
_GAMEPAD_GET_SEND_DIR = _THIS_DIR.parent / "gamepad_get_send"
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_GAMEPAD_GET_SEND_DIR))

import _gripper_config as cfg  # noqa: E402
from _gamepad_reader import GamepadReader, GamepadState  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from control_msgs.msg import GripperCommand  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402


__all__ = ["main", "GamepadGripperPublisher"]


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


class GamepadGripperPublisher(Node):
    def __init__(self) -> None:
        super().__init__("gamepad_gripper_publisher")

        # ── 发布器：左右夹爪各一个 ──
        self._grip_pub = {
            "left": self.create_publisher(GripperCommand, cfg.GRIPPER_LEFT_TOPIC, cfg.QOS_DEPTH),
            "right": self.create_publisher(GripperCommand, cfg.GRIPPER_RIGHT_TOPIC, cfg.QOS_DEPTH),
        }

        # ── 状态变量 ──
        # jog_dir : 当前点动方向 "closing" / "opening" / None(未激活)
        self._jog_dir: str | None = None
        # jog_pos : 本次 jog 会话中每侧的当前命令位置（从实际反馈起步）
        self._jog_pos = {"left": cfg.GRIPPER_OPEN_POS, "right": cfg.GRIPPER_OPEN_POS}
        # actual_pos : 最近一次状态反馈的实际 position（若话题不可用则保持上次命令值）
        self._actual_pos = {"left": cfg.GRIPPER_OPEN_POS, "right": cfg.GRIPPER_OPEN_POS}
        # last_sent : 上次已发布的 position（死区判定基准 + 反馈不可用时的退回值）
        self._last_sent = {"left": cfg.GRIPPER_OPEN_POS, "right": cfg.GRIPPER_OPEN_POS}
        # 扳机按下状态（边沿检测用）
        self._prev_close = False
        self._prev_open = False

        # ── 夹爪 state 反馈订阅 ──
        self.create_subscription(
            JointState, cfg.GRIPPER_LEFT_STATE_TOPIC,
            self._make_state_cb("left"), cfg.QOS_DEPTH)
        self.create_subscription(
            JointState, cfg.GRIPPER_RIGHT_STATE_TOPIC,
            self._make_state_cb("right"), cfg.QOS_DEPTH)

        # ── 手柄读取器 ──
        self._reader = GamepadReader(
            device_index=cfg.JOY_DEVICE_INDEX,
            device_name=cfg.JOY_DEVICE_NAME,
            device_guid=cfg.JOY_DEVICE_GUID,
            device_path=cfg.JOY_DEVICE_PATH,
            headless=cfg.JOY_HEADLESS,
        )
        self._reader.start()

        # ── 定时器 ──
        self._dt = 1.0 / max(cfg.POLL_HZ, 1.0)
        self._timer = self.create_timer(self._dt, self._on_timer)

        if cfg.GRIPPER_ENABLED:
            self.get_logger().info(
                f"gamepad_gripper_publisher v4 已启动（双臂同步时间点动）: "
                f"LT(axis{cfg.GRIPPER_LEFT_AXIS})=闭合 "
                f"RT(axis{cfg.GRIPPER_RIGHT_AXIS})=张开 "
                f"→ {cfg.GRIPPER_LEFT_TOPIC} & {cfg.GRIPPER_RIGHT_TOPIC} "
                f"range=[{cfg.GRIPPER_OPEN_POS}, {cfg.GRIPPER_CLOSE_POS}] "
                f"jog_rate={cfg.GRIPPER_JOG_RATE} units/s "
                f"press_thr={cfg.GRIPPER_PRESS_THR} release_thr={cfg.GRIPPER_RELEASE_THR} "
                f"deadband={cfg.GRIPPER_SEND_DEADBAND} max_effort={cfg.GRIPPER_MAX_EFFORT} "
                f"hz={cfg.POLL_HZ}"
            )
        else:
            self.get_logger().warn("夹爪控制已在配置中禁用 (gripper.enabled=false)")

    # ════════════════════════════════════════════════════════════
    #  主循环
    # ════════════════════════════════════════════════════════════

    def _on_timer(self) -> None:
        if not cfg.GRIPPER_ENABLED:
            return
        state: GamepadState = self._reader.get_state()
        if not state.connected:
            # 断连：停止 jog 但保持最后位置
            if self._jog_dir is not None:
                self._end_jog("手柄断连")
            return

        axes = state.axes
        # 读 LT / RT 轴值
        lt_idx = cfg.GRIPPER_LEFT_AXIS
        rt_idx = cfg.GRIPPER_RIGHT_AXIS
        lt_v = float(axes[lt_idx]) if lt_idx is not None and 0 <= lt_idx < len(axes) else 0.0
        rt_v = float(axes[rt_idx]) if rt_idx is not None and 0 <= rt_idx < len(axes) else 0.0

        close_pressed = lt_v > cfg.GRIPPER_PRESS_THR
        open_pressed = rt_v > cfg.GRIPPER_PRESS_THR
        close_released = lt_v < cfg.GRIPPER_RELEASE_THR
        open_released = rt_v < cfg.GRIPPER_RELEASE_THR

        # ── 互斥：同时按下 → 不动作 ──
        if close_pressed and open_pressed:
            if self._jog_dir is not None:
                self._end_jog("LT/RT 同时按下，互斥停止")
            self._prev_close = close_pressed
            self._prev_open = open_pressed
            return

        # ── 确定当前请求方向 ──
        want_dir: str | None = None
        if close_pressed:
            want_dir = "closing"
        elif open_pressed:
            want_dir = "opening"

        # ── 边沿检测：开始 / 结束 / 切换方向 ──
        if want_dir is not None and self._jog_dir != want_dir:
            # 新会话开始（或方向切换）
            if self._jog_dir is not None:
                self._end_jog("方向切换")
            self._start_jog(want_dir)
        elif want_dir is None and self._jog_dir is not None:
            # 松开 → 结束
            self._end_jog("松开")

        # ── jog 进行中：每 tick 累加位移 ──
        if self._jog_dir is not None:
            self._jog_tick()

        self._prev_close = close_pressed
        self._prev_open = open_pressed

    # ════════════════════════════════════════════════════════════
    #  jog 会话管理
    # ════════════════════════════════════════════════════════════

    def _start_jog(self, direction: str) -> None:
        """开始一次 jog 会话：从实际反馈位置起步。"""
        self._jog_dir = direction
        # 以实际夹爪状态为起点（若反馈不可用则退回 last_sent）
        for side in ("left", "right"):
            self._jog_pos[side] = self._actual_pos[side]
        cn_dir = "闭合" if direction == "closing" else "张开"
        self.get_logger().info(
            f"双臂夹爪 jog 开始（方向={cn_dir}）"
            f" 起点: L={self._jog_pos['left']:.1f} R={self._jog_pos['right']:.1f}"
        )

    def _end_jog(self, reason: str) -> None:
        """结束 jog 会话：补发精确保持位置。"""
        if self._jog_dir is None:
            return
        # 补发：确保最终位置精确送达（死区可能漏掉最后一点）
        for side in ("left", "right"):
            if abs(self._jog_pos[side] - self._last_sent[side]) > 0.3:
                self._publish(side, self._jog_pos[side])
        cn_dir = "闭合" if self._jog_dir == "closing" else "张开"
        self.get_logger().info(
            f"双臂夹爪 jog 结束（{reason}）"
            f" 保持: L={self._last_sent['left']:.1f} R={self._last_sent['right']:.1f}"
        )
        self._jog_dir = None

    def _jog_tick(self) -> None:
        """每 tick 按速率朝 闭合/张开 端点走一步（不越过端点），越过死区才发布。"""
        step = float(cfg.GRIPPER_JOG_RATE) * self._dt
        target = cfg.GRIPPER_CLOSE_POS if self._jog_dir == "closing" else cfg.GRIPPER_OPEN_POS

        for side in ("left", "right"):
            self._jog_pos[side] += _clamp(target - self._jog_pos[side], -step, step)
            if abs(self._jog_pos[side] - self._last_sent[side]) > cfg.GRIPPER_SEND_DEADBAND:
                self._publish(side, self._jog_pos[side])

    # ════════════════════════════════════════════════════════════
    #  发布 & 反馈
    # ════════════════════════════════════════════════════════════

    def _publish(self, side: str, pos: float) -> None:
        cmd = GripperCommand()
        cmd.position = float(pos)
        cmd.max_effort = float(cfg.GRIPPER_MAX_EFFORT)
        self._grip_pub[side].publish(cmd)
        self._last_sent[side] = float(pos)

    def _make_state_cb(self, side: str):
        """夹爪 state 反馈回调：始终更新 actual_pos；非 jog 时同步 last_sent。"""
        def _cb(msg: JointState) -> None:
            try:
                if msg.position:
                    p = float(msg.position[0])
                    self._actual_pos[side] = _clamp(
                        p,
                        min(cfg.GRIPPER_OPEN_POS, cfg.GRIPPER_CLOSE_POS),
                        max(cfg.GRIPPER_OPEN_POS, cfg.GRIPPER_CLOSE_POS),
                    )
                    # 非 jog 期间：用实测值同步 last_sent，避免下次 jog 起点偏差
                    if self._jog_dir is None:
                        self._last_sent[side] = self._actual_pos[side]
                        self._jog_pos[side] = self._actual_pos[side]
            except Exception:
                pass
        return _cb

    def destroy(self) -> None:
        try:
            self._reader.stop()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(
        description="手柄 LT/RT → 双臂夹爪同步时间点动 (GripperCommand)")
    parser.add_argument("--config", default=None, help="gripper_config.yaml 路径")
    args = parser.parse_args()

    cfg.load_gripper_config(args.config)

    rclpy.init()
    node = GamepadGripperPublisher()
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
