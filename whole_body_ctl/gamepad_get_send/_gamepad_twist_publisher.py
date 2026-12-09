#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gamepad_twist_publisher.py
===========================
将手柄摇杆轴数据转换为 ``geometry_msgs/msg/TwistStamped``
并发布到 ``/move/ManualMoveCmd`` 话题。

功能
----
- 读取 GamepadState.axes，按 YAML 配置的 axis_mapping / scale / invert 计算
  TwistStamped.twist 各分量
- deadzone 死区处理：小幅漂移归零
- 比例放大：轴值 × scale 得到实际速度
- 底盘/手臂摇杆互斥门控（gate_buttons=LB/RB）：按住则底盘发零、摇杆让给
  tcp_jog 手臂点动；都抬起才跟随摇杆
- 质心保护门控（珞石版新增）：点动服务端发布的质心状态不是 OK 时底盘发零
  （见 gamepad_com_guard/com_guard_config.yaml 的 gate 段）
- 自持 rclpy Node + spin 线程
- ``publish(state)``：外层主循环每帧调用一次

设计意图
--------
- 与 _gamepad_ros_publisher.py (Int32) 并行使用，互不干扰
- 二者可共享同一 rclpy context（先 init 的那个负责 rclpy.init）
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from typing import List

# 支持扁平化导入
sys.path.insert(0, str(Path(__file__).parent.resolve()))
sys.path.insert(0, str(Path(__file__).parent.resolve().parent / "gamepad_com_guard"))

import _gamepad_config as gpc  # noqa: E402
from _gamepad_reader import GamepadState  # noqa: E402
from com_state_gate import ComStateGate  # noqa: E402


__all__ = ["TwistPublisher"]


# Twist 6 个字段的固定顺序
_TWIST_FIELDS = [
    "linear_x", "linear_y", "linear_z",
    "angular_x", "angular_y", "angular_z",
]


class TwistPublisher:
    """
    geometry_msgs/msg/TwistStamped 发布器。

    每次调用 ``publish(state)`` 时：
        1. 从 state.axes 中按 axis_mapping 取出对应轴值
        2. 死区判断 → 取反（invert）→ 乘以 scale 系数
        3. 组装 TwistStamped 消息 → 发布

    Parameters
    ----------
    topic      : 目标话题（默认 /move/ManualMoveCmd）
    frame_id   : TwistStamped.header.frame_id
    qos_depth  : QoS 队列深度
    """

    def __init__(
        self,
        topic:     str = "/move/ManualMoveCmd",
        frame_id:  str = "base_link",
        qos_depth: int = 10,
        on_change: bool = False,
    ) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from geometry_msgs.msg import TwistStamped

        self._rclpy = rclpy
        self._TwistStamped = TwistStamped

        # ── ROS2 初始化 ──
        if not rclpy.ok():
            rclpy.init()

        node_name = f"gamepad_twist_pub_{int(time.time() * 1000)}"
        self._node = Node(node_name)
        print(f"[TwistPublisher] ROS2 节点: {node_name}")

        qos = QoSProfile(
            depth=int(qos_depth),
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._topic    = topic
        self._frame_id = frame_id
        # on_change=True：仅数值变化时发布；False（默认）：每帧持续发布。
        # 底盘需要连续 cmd_vel 指令流（看门狗），故默认持续发布。
        self._on_change = on_change
        self._pub = self._node.create_publisher(TwistStamped, topic, qos)
        print(f"[TwistPublisher] 发布话题: {topic} (geometry_msgs/TwistStamped)")

        # ── 底盘手动模式使能服务客户端 ──
        # 接口要求：发布 /move/ManualMoveCmd 之前，必须先调用
        #   /move/SetControlMode {mode: 1}  将底盘切到手动控制模式，
        # 否则底盘会忽略速度指令。move 包类型需 source agv 工作空间。
        self._SetControlMode = None
        self._mode_client = None
        try:
            from move.srv import SetControlMode
            self._SetControlMode = SetControlMode
            self._mode_client = self._node.create_client(
                SetControlMode, "/move/SetControlMode"
            )
            print("[TwistPublisher] 已创建服务客户端: /move/SetControlMode")
        except Exception as exc:
            print(
                "[TwistPublisher] ⚠ 无法导入 move.srv.SetControlMode（请 source "
                f"agv 工作空间后再启动）: {exc}"
            )

        # 配置缓存（避免主循环每帧查字典）
        self._deadzone = gpc.TWIST_DEADZONE
        self._scale    = gpc.TWIST_SCALE.copy()
        self._mapping  = gpc.TWIST_AXIS_MAPPING.copy()
        self._invert   = gpc.TWIST_INVERT.copy()
        # 底盘/手臂摇杆互斥门控按键（LB=4/RB=5=tcp_jog 死人开关）：
        # 按住任一则底盘发零、摇杆让给手臂点动；都抬起才跟随摇杆。空列表=不门控。
        self._gate_buttons: List[int] = list(gpc.TWIST_GATE_BUTTONS)
        self._com_gate = ComStateGate(self._node)
        self._com_block_log_t = 0.0

        # spin 线程
        self._running = True
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True, name="twist_pub_spin",
        )
        self._spin_thread.start()

        # 变化检测缓存：上一次实际发布的 twist 分量
        self._last_vals: List[float] = [float('nan')] * 6  # nan 保证首帧必触发
        # 变化判定精度（绝对差 < eps 视为未变）
        self._change_eps: float = 1e-4

    # ---- 公共接口 ----

    def enable_manual_mode(self, mode: int = 1, wait_timeout: float = 10.0) -> None:
        """
        后台线程调用 /move/SetControlMode {mode} 将底盘切到手动控制模式。

        非阻塞：内部起一个 daemon 线程 wait_for_service + call_async，
        由已有的 spin 线程驱动 future 完成。服务未就绪时打印告警后退出。
        """
        if self._mode_client is None or self._SetControlMode is None:
            return

        def _worker():
            try:
                if not self._mode_client.wait_for_service(timeout_sec=wait_timeout):
                    print(
                        f"[TwistPublisher] ⚠ 服务 /move/SetControlMode 在 "
                        f"{wait_timeout}s 内未就绪（底盘 move 节点可能未运行）"
                    )
                    return
                req = self._SetControlMode.Request()
                req.mode = int(mode)
                print(f"[TwistPublisher] 调用 /move/SetControlMode mode={mode} ...")
                future = self._mode_client.call_async(req)
                t0 = time.time()
                while self._running and not future.done() and (time.time() - t0) < wait_timeout:
                    time.sleep(0.05)
                if future.done():
                    resp = future.result()
                    print(
                        "[TwistPublisher] ✅ SetControlMode 响应: "
                        f"error_code={resp.error_code} error_msg='{resp.error_msg}'"
                    )
                else:
                    print("[TwistPublisher] ⚠ SetControlMode 调用超时，无响应")
            except Exception as exc:
                print(f"[TwistPublisher] SetControlMode 调用异常: {exc}")

        threading.Thread(
            target=_worker, daemon=True, name="set_control_mode",
        ).start()

    def publish(self, state: GamepadState) -> bool:
        """
        从 GamepadState 计算速度并发布 TwistStamped。

        门控优先：按住任一 gate_button（LB/RB=tcp_jog 死人开关）时，摇杆让给
        手臂点动，本方法直接发全零；都抬起时才按摇杆计算底盘速度。
        默认持续模式（on_change=False）：每次调用都发布，形成连续指令流；
        变化模式（on_change=True）：仅在数值变化超过 eps 时发布。

        Returns
        -------
        True  : 发布成功（或变化模式下因值未变而无需发布）
        False : 发布失败
        """
        if not state.connected:
            # 未连接时发送全零（持续模式每帧都发；变化模式仅在上一帧非零时发一次）
            zero_vals = [0.0] * 6
            if not self._on_change or self._has_changed(zero_vals):
                self._last_vals = zero_vals
                return self._publish_zero()
            return True

        # 底盘/手臂摇杆互斥门控：按住任一 gate_button（LB/RB=tcp_jog 死人开关）
        # 时摇杆让给手臂点动，底盘发零；都抬起才跟随摇杆驱动底盘。
        if self._gate_buttons and self._gate_held(state):
            zero_vals = [0.0] * 6
            if not self._on_change or self._has_changed(zero_vals):
                self._last_vals = zero_vals
                return self._publish_zero()
            return True

        try:
            axes = state.axes
            vals = self._compute_twist(axes)

            allowed, com_state = self._com_gate.check()
            if not allowed:
                if any(vals) and time.time() - self._com_block_log_t > 3.0:
                    self._com_block_log_t = time.time()
                    print(f"[TwistPublisher] 底盘指令被质心保护拦下（状态 {com_state}）："
                          + ("点动服务端 gamepad_tcp_jog 未运行" if com_state == "UNKNOWN" else "先回收质心"))
                vals = [0.0] * 6

            # 变化模式：仅在数值变化时才发布；
            # 持续模式：每帧都发（底盘看门狗需要连续指令流，否则断流停车）
            if self._on_change and not self._has_changed(vals):
                return True

            self._last_vals = vals[:]
            msg = self._TwistStamped()
            msg.header.stamp    = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._frame_id
            msg.twist.linear.x  = vals[0]
            msg.twist.linear.y  = vals[1]
            msg.twist.linear.z  = vals[2]
            msg.twist.angular.x = vals[3]
            msg.twist.angular.y = vals[4]
            msg.twist.angular.z = vals[5]
            self._pub.publish(msg)
            return True
        except Exception as exc:
            print(f"[TwistPublisher] 发布异常: {exc}")
            return False

    def _gate_held(self, state: GamepadState) -> bool:
        """任一 gate_button 处于按下态则返回 True（越界索引安全忽略）。"""
        buttons = getattr(state, "buttons", None) or []
        return any(
            0 <= b < len(buttons) and buttons[b] == 1
            for b in self._gate_buttons
        )

    def _has_changed(self, new_vals: List[float]) -> bool:
        """比较新旧 twist 值，任一分量差异 > eps 即视为已变化。"""
        eps = self._change_eps
        for old, new in zip(self._last_vals, new_vals):
            # nan (首帧) 与任何值比都算变化
            if old != old:  # math.isnan
                return True
            if abs(new - old) > eps:
                return True
        return False

    def stop(self) -> None:
        """停止 spin 线程 & 销毁节点。"""
        self._running = False
        # 发送最后一帧全零保安全
        try:
            self._publish_zero()
        except Exception:
            pass
        try:
            self._node.destroy_node()
        except Exception:
            pass

    # ---- 内部实现 ----

    def _compute_twist(self, axes: List[float]) -> List[float]:
        """
        按 axis_mapping + deadzone + invert + scale 计算 6 个 twist 分量。

        返回 [lx, ly, lz, ax, ay, az]。
        """
        result = [0.0] * 6
        dz = self._deadzone
        for i, field in enumerate(_TWIST_FIELDS):
            axis_idx = self._mapping.get(field, -1)
            if axis_idx < 0 or axis_idx >= len(axes):
                continue
            val = axes[axis_idx]
            # 死区
            if abs(val) < dz:
                val = 0.0
            # 取反
            if self._invert.get(field, False):
                val = -val
            # 比例放大
            scale = self._scale.get(field, 0.0)
            result[i] = val * scale
        return result

    def _publish_zero(self) -> bool:
        """发布全零 TwistStamped（停车）。"""
        try:
            msg = self._TwistStamped()
            msg.header.stamp    = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._frame_id
            # linear/angular 默认全零
            self._pub.publish(msg)
            return True
        except Exception:
            return False

    def _spin_loop(self) -> None:
        """ROS2 spin 线程。"""
        while self._running and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.005)
            except Exception:
                pass
            time.sleep(0.001)
