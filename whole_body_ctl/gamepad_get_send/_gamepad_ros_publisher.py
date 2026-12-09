#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gamepad_ros_publisher.py
=========================
向 ``/motion_ctl/whole_ctl`` 话题发布 ``std_msgs/msg/Int32`` 的 ROS2 节点封装。

功能
----
- 自动 rclpy.init（若尚未初始化）
- 内建后台 spin 线程，避免与外层 rclpy 状态耦合
- ``publish(code)`` 立即发送一次 Int32
- 可选定时器（``start_timer(hz)``）以指定频率重复发布 last_code

设计意图
--------
- 独立成模块，便于替换成 rosbridge / DDS 客户端 / 单元测试桩
- 与 F1_state_viewer.py 使用相同的 rclpy 风格：Node + create_publisher + QoS
"""

from __future__ import annotations

import threading
import time
from typing import Optional


__all__ = ["Int32Publisher"]


class Int32Publisher:
    """
    std_msgs/msg/Int32 单话题发布器（自持 rclpy Node）。

    Parameters
    ----------
    topic     : 目标话题名（默认 /motion_ctl/whole_ctl）
    qos_depth : QoS 队列深度（默认 10）
    node_name : ROS2 节点名前缀，末尾会自动追加毫秒时间戳保证唯一
    """

    def __init__(
        self,
        topic:     str = "/motion_ctl/whole_ctl",
        qos_depth: int = 10,
        node_name: str = "gamepad_int32_publisher",
    ) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from std_msgs.msg import Int32

        # 保存类引用，减少后续多次导入
        self._rclpy = rclpy
        self._Int32 = Int32

        # ── ROS2 初始化 ──
        if not rclpy.ok():
            rclpy.init()

        full_name  = f"{node_name}_{int(time.time() * 1000)}"
        self._node = Node(full_name)
        print(f"[Int32Publisher] ROS2 节点: {full_name}")

        # ── 发布器（RELIABLE + KEEP_LAST） ──
        qos = QoSProfile(
            depth=int(qos_depth),
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._topic = topic
        self._pub   = self._node.create_publisher(Int32, topic, qos)
        print(f"[Int32Publisher] 发布话题: {topic} (std_msgs/Int32, depth={qos_depth})")

        # ── 缓存最近一次发布的 code ──
        self._last_code: Optional[int] = None
        self._pub_lock = threading.Lock()

        # ── ROS2 spin 线程 ──
        self._running     = True
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True, name="int32_pub_spin",
        )
        self._spin_thread.start()

        # ── 可选定时线程（由 start_timer 启动）──
        self._timer_thread: Optional[threading.Thread] = None
        self._timer_hz:     float = 0.0

    # ---- 公共接口 ----

    def publish(self, code: int) -> bool:
        """
        立即发布一次 Int32(code)，并缓存为 last_code。

        Returns
        -------
        True  : 发布成功
        False : 发布异常（异常已打印，不再抛出）
        """
        try:
            msg = self._Int32()
            msg.data = int(code)
            with self._pub_lock:
                self._pub.publish(msg)
                self._last_code = int(code)
            return True
        except Exception as exc:
            print(f"[Int32Publisher] 发布异常 code={code}: {exc}")
            return False

    @property
    def last_code(self) -> Optional[int]:
        """返回最近一次成功发布的 Int32 值；从未发布时返回 None。"""
        with self._pub_lock:
            return self._last_code

    def start_timer(self, hz: float) -> None:
        """
        启动定时发布线程：按 ``hz`` 频率将 last_code 重发一次。
        若 last_code 尚未设置（首次），则跳过该次发布。

        重复调用会替换旧定时线程。
        """
        self.stop_timer()
        if hz <= 0.0:
            return
        self._timer_hz = float(hz)
        self._timer_thread = threading.Thread(
            target=self._timer_loop, daemon=True, name="int32_pub_timer",
        )
        self._timer_thread.start()
        print(f"[Int32Publisher] 定时重复发布已启动 ({hz:.1f} Hz)")

    def stop_timer(self) -> None:
        """停止定时发布线程（若正在运行）。"""
        # 通过 _timer_hz=0 让 _timer_loop 自己退出
        self._timer_hz = 0.0
        self._timer_thread = None

    def stop(self) -> None:
        """停止 spin 线程 & 定时线程，并销毁节点。"""
        self._running = False
        self.stop_timer()
        try:
            self._node.destroy_node()
        except Exception:
            pass
        # 注意：这里不主动调用 rclpy.shutdown()，因为外层可能仍在使用 rclpy

    # ---- 内部线程 ----

    def _spin_loop(self) -> None:
        """ROS2 spin 线程，独立运行避免 executor 冲突。"""
        while self._running and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.005)
            except Exception:
                pass
            time.sleep(0.001)

    def _timer_loop(self) -> None:
        """定时线程：以 self._timer_hz 频率重发 last_code。"""
        while self._running and self._timer_hz > 0.0:
            hz = self._timer_hz
            dt = 1.0 / max(hz, 1.0)
            t0 = time.time()

            with self._pub_lock:
                code = self._last_code
            if code is not None:
                try:
                    msg = self._Int32()
                    msg.data = int(code)
                    self._pub.publish(msg)
                except Exception as exc:
                    print(f"[Int32Publisher] 定时发布异常: {exc}")

            sleep_t = dt - (time.time() - t0)
            if sleep_t > 0:
                time.sleep(sleep_t)
