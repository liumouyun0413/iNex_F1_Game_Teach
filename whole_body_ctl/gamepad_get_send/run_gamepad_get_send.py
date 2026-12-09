#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_gamepad_get_send.py
=======================
gamepad_get_send 模块的独立可运行入口。

功能
----
1. 加载 ``gamepad_config.yaml`` 配置（可通过 --config 指定）
2. 后台线程读取手柄全量数据（按钮 + 摇杆轴 + D-pad）
3. 【可选，publisher.enabled=true 时】调用 GamepadRemapper 将全量数据映射为
   单个 Int32 命令码，经 ``/motion_ctl/whole_ctl`` (std_msgs/Int32) 发布。
   生产环境该话题由 gamepad_pose_ctl 独占，故默认 enabled=false 关闭此转发，
   避免与 pose_ctl 双发布者互相打架。
4. 【常驻】将左右摇杆 → ``/move/ManualMoveCmd`` (geometry_msgs/TwistStamped)
   底盘速度指令；按住 LB/RB(=tcp_jog 死人开关) 时摇杆让给手臂点动、底盘发零，
   都抬起时摇杆才驱动底盘（gate_buttons 门控）。

命令行使用
----------
    # 使用同目录默认配置
    python3 run_gamepad_get_send.py

    # 指定其他 YAML
    python3 run_gamepad_get_send.py --config /path/to/gamepad_config.yaml

    # 覆盖默认设备索引
    python3 run_gamepad_get_send.py --joy-index 1

    # 关闭 publish_on_change（只按定时频率发布）
    python3 run_gamepad_get_send.py --no-on-change

依赖
----
    pip install pygame pyyaml
    需已 source ROS2 环境 (rclpy, std_msgs)
"""

from __future__ import annotations

import argparse
import io
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

# ── 路径设置：将本目录加入 sys.path，支持平铺式导入 ──
_THIS_DIR = Path(__file__).parent.resolve()
sys.path.insert(0, str(_THIS_DIR))

import _gamepad_config as gpc  # noqa: E402
from _gamepad_config import load_gamepad_config, print_config_summary  # noqa: E402
from _gamepad_reader import GamepadReader  # noqa: E402
from _gamepad_remapper import GamepadRemapper  # noqa: E402
from _gamepad_ros_publisher import Int32Publisher  # noqa: E402
from _gamepad_twist_publisher import TwistPublisher  # noqa: E402


__all__ = ["main", "GamepadPublishBridge"]


# ============================================================
#  日志 Tee —— 同时输出到终端和文件
# ============================================================

class _TeeWriter(io.TextIOBase):
    """
    将 write/flush 同时转发给原始 stdout 和日志文件。
    每行自动加上时间戳前缀（写入文件时）。
    """

    def __init__(self, original_stream, log_file) -> None:
        super().__init__()
        self._orig = original_stream
        self._file = log_file   # 共享的文件句柄
        self._lock = threading.Lock()

    def write(self, text: str) -> int:
        if not text:
            return 0
        with self._lock:
            # 终端正常输出（无时间戳）
            self._orig.write(text)
            # 文件写入：每行加时间戳
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            for line in text.splitlines(keepends=True):
                if line.strip():  # 跳过纯空行
                    self._file.write(f"[{ts}] {line}")
                else:
                    self._file.write(line)
        return len(text)

    def flush(self) -> None:
        self._orig.flush()
        self._file.flush()


def _setup_logging(log_path: str) -> None:
    """
    将 sys.stdout / sys.stderr 重定向到 TeeWriter，
    使所有 print() 输出同时写入指定日志文件。
    """
    log_dir = os.path.dirname(log_path)
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)

    # stdout 和 stderr 共享同一个文件句柄（覆盖模式，每次启动清空旧日志）
    log_file = open(log_path, "w", encoding="utf-8", buffering=1)  # 行缓冲
    sep = f"{'='*60}\n  启动时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n{'='*60}\n"
    log_file.write(sep)

    sys.stdout = _TeeWriter(sys.stdout, log_file)  # type: ignore[assignment]
    sys.stderr = _TeeWriter(sys.stderr, log_file)  # type: ignore[assignment]
    print(f"[日志] 已启用文件日志: {log_path}")


class GamepadPublishBridge:
    """
    读取 → 重映射 → 发布 的主循环封装。

    使用方式
    --------
        bridge = GamepadPublishBridge()
        bridge.start()   # 非阻塞，启动后台线程
        bridge.run()     # 阻塞主线程，直到 Ctrl+C
    """

    def __init__(self) -> None:
        # 手柄读取器（优先 device_path，其次 name / guid 匹配，回退到 index）
        self._reader = GamepadReader(
            device_index = gpc.JOY_DEVICE_INDEX,
            device_name  = gpc.JOY_DEVICE_NAME,
            device_guid  = gpc.JOY_DEVICE_GUID,
            device_path  = gpc.JOY_DEVICE_PATH,
            headless     = gpc.JOY_HEADLESS,
        )

        # 重映射器 + Int32 发布器（按钮/Hat → /motion_ctl/whole_ctl）
        # 仅当 publisher.enabled=true 时创建；生产环境该话题由 gamepad_pose_ctl
        # 独占，enabled=false 关闭全量转发，本桥只做底盘 Twist（避免双发布者打架）。
        if gpc.PUB_ENABLED:
            self._remapper = GamepadRemapper()
            self._publisher = Int32Publisher(
                topic     = gpc.PUB_TOPIC,
                qos_depth = gpc.PUB_QOS_DEPTH,
            )
        else:
            self._remapper = None
            self._publisher = None

        # ROS2 TwistStamped 发布器（左右摇杆 → /move/ManualMoveCmd）
        self._twist_pub = TwistPublisher(
            topic     = gpc.TWIST_TOPIC,
            frame_id  = gpc.TWIST_FRAME_ID,
            qos_depth = gpc.TWIST_QOS_DEPTH,
            on_change = gpc.TWIST_ON_CHANGE,
        )

        # 主循环控制
        self._running = True
        self._loop_thread: threading.Thread | None = None

        # 统计
        self._loop_count   = 0
        self._start_time   = time.time()
        self._last_stat_t  = time.time()

        # 注册退出键回调（若配置了 exit_button）
        self._reader.set_exit_callback(self.stop)

        # 未映射按钮打印回调（辅助调试）——仅全量转发模式下有意义
        if gpc.PUB_ENABLED:
            self._reader.set_button_edge_callback(self._on_button_edge)

    # ---- 生命周期 ----

    def start(self) -> None:
        """启动读取线程 + 主发布循环线程（非阻塞）。"""
        self._reader.start()

        # 接口要求：发速度指令前先调用 /move/SetControlMode {mode:1}
        # 将底盘切到手动控制模式（后台线程异步执行，不阻塞启动）
        self._twist_pub.enable_manual_mode(1)

        self._loop_thread = threading.Thread(
            target=self._publish_loop, daemon=True, name="gamepad_pub_loop",
        )
        self._loop_thread.start()
        if gpc.PUB_ENABLED:
            print(
                f"[Bridge] 发布循环已启动: int32_topic={gpc.PUB_TOPIC} "
                f"pub_hz={gpc.PUB_HZ}Hz on_change={gpc.PUB_ON_CHANGE}"
            )
        else:
            print(
                f"[Bridge] 发布循环已启动(底盘-only): Int32 转发已禁用 "
                f"(publisher.enabled=false)，仅发底盘 Twist topic={gpc.TWIST_TOPIC} "
                f"gate_buttons={gpc.TWIST_GATE_BUTTONS}"
            )

    def run(self) -> None:
        """阻塞主线程，等待 Ctrl+C。通常在 start() 之后调用。"""
        try:
            print("[Bridge] 运行中... 按 Ctrl+C 退出")
            while self._running:
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n[Bridge] 用户中断")
        finally:
            self.stop()

    def stop(self) -> None:
        """停止所有线程并清理资源。"""
        if not self._running:
            return
        self._running = False
        try:
            self._reader.stop()
        except Exception:
            pass
        if self._publisher is not None:
            try:
                self._publisher.stop()
            except Exception:
                pass
        try:
            self._twist_pub.stop()
        except Exception:
            pass
        try:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        print("[Bridge] 已停止")

    # ---- 回调 ----

    def _on_button_edge(self, btn_idx: int) -> None:
        """
        按钮上升沿回调（辅助日志）：未在 button_map 中的按钮打印其 index，
        方便运维扩展 YAML 映射表。
        """
        if btn_idx not in gpc.BUTTON_MAP:
            print(f"[Bridge] 按下未映射按钮 idx={btn_idx}（可加入 button_map）")

    # ---- 主循环 ----

    def _publish_loop(self) -> None:
        """
        主发布循环（频率由 gpc.PUB_HZ 决定）：
          - 读取最新 GamepadState
          - Int32（publisher.enabled=true 时）: 仅在按钮/Hat 映射码变化时发布
          - TwistStamped: 每帧持续发布，内部按 gate_buttons 门控底盘/手臂摇杆
        """
        dt = 1.0 / max(gpc.PUB_HZ, 1.0)
        _STAT_INTERVAL = 5.0  # 每 5s 打印一次统计

        while self._running:
            t0 = time.time()
            try:
                state = self._reader.get_state()

                # Int32: 仅在全量转发启用时映射并按需发布（数值变化时）
                if self._remapper is not None:
                    code, changed, reason = self._remapper.process(state)
                    if changed:
                        self._publisher.publish(code)
                        print(
                            f"[Bridge] code changed → {code} ({reason}) "
                            f"conn={state.connected}"
                        )

                # TwistStamped: 默认每帧持续发布（底盘需要连续指令流）；
                # 若 TWIST_ON_CHANGE=True 则仅在摇杆计算值变化时发布。
                # 内部按 gate_buttons(LB/RB) 门控：按住则摇杆让给手臂、底盘发零。
                self._twist_pub.publish(state)

                self._loop_count += 1

                # 定期统计打印
                now = time.time()
                if now - self._last_stat_t >= _STAT_INTERVAL:
                    freq = self._loop_count / max(now - self._start_time, 1e-9)
                    extra = ""
                    if self._remapper is not None:
                        extra = (
                            f"last_code={self._remapper.last_code} "
                            f"reason={self._remapper.last_reason} "
                        )
                    print(
                        f"[Bridge] loop={self._loop_count} freq={freq:.1f}Hz "
                        f"{extra}"
                        f"joy={'Y' if state.connected else 'N'}"
                    )
                    self._last_stat_t = now

            except Exception as exc:
                print(f"[Bridge] publish loop error: {exc}")

            sleep_t = dt - (time.time() - t0)
            if sleep_t > 0:
                time.sleep(sleep_t)


# ============================================================
#  CLI 入口
# ============================================================

def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "手柄 → 底盘 Twist(/move/ManualMoveCmd) 发布器；"
            "可选全量 Int32 转发(/motion_ctl/whole_ctl, publisher.enabled 控制)"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""示例:
  python3 run_gamepad_get_send.py
  python3 run_gamepad_get_send.py --config my_map.yaml
  python3 run_gamepad_get_send.py --joy-path /dev/input/by-id/usb-_GameSir-Dongle_5F6FE50F-event-joystick
  python3 run_gamepad_get_send.py --headless
  python3 run_gamepad_get_send.py --joy-index 1
  python3 run_gamepad_get_send.py --joy-name "GameSir-T4"
  python3 run_gamepad_get_send.py --joy-guid 030000005e0400008e02000010010000
  python3 run_gamepad_get_send.py --no-on-change
  python3 run_gamepad_get_send.py --log /tmp/gamepad.log
""",
    )
    parser.add_argument("--config", type=str, default=None,
                        help="YAML 配置路径（默认: 同目录 gamepad_config.yaml）")
    parser.add_argument("--joy-path", type=str, default=None,
                        help="覆盖 joystick.device_path（Linux 固定设备路径，如 /dev/input/by-id/xxx）")
    parser.add_argument("--headless", action="store_true", default=None,
                        help="无头环境模式（机器人/服务器，自动 SDL_VIDEODRIVER=dummy）")
    parser.add_argument("--joy-index", type=int, default=None,
                        help="覆盖 YAML 中的 joystick.device_index")
    parser.add_argument("--joy-name", type=str, default=None,
                        help="覆盖 YAML 中的 joystick.device_name（手柄产品名子串，忽略大小写）")
    parser.add_argument("--joy-guid", type=str, default=None,
                        help="覆盖 YAML 中的 joystick.device_guid（SDL2 GUID，精确匹配）")
    parser.add_argument("--no-on-change", action="store_true",
                        help="关闭 publish_on_change，仅按 publish_hz 定时发布")
    parser.add_argument("--log", type=str, default=str(_THIS_DIR / "gamepad.log"),
                        help="日志文件路径（默认: 同目录 gamepad.log，设为 '' 禁用）")
    args = parser.parse_args()

    # ── 设置日志 ──
    if args.log:
        _setup_logging(args.log)

    # ── 加载配置 ──
    load_gamepad_config(args.config)

    # 覆盖字段
    if args.joy_path is not None:
        gpc.JOY_DEVICE_PATH = str(args.joy_path).strip()
    if args.headless is not None and args.headless:
        gpc.JOY_HEADLESS = True
    if args.joy_index is not None:
        gpc.JOY_DEVICE_INDEX = int(args.joy_index)
    if args.joy_name is not None:
        gpc.JOY_DEVICE_NAME = str(args.joy_name).strip()
    if args.joy_guid is not None:
        gpc.JOY_DEVICE_GUID = str(args.joy_guid).strip()
    if args.no_on_change:
        gpc.PUB_ON_CHANGE = False

    print_config_summary()

    # ── 启动桥接 ──
    bridge = GamepadPublishBridge()
    bridge.start()
    bridge.run()


if __name__ == "__main__":
    main()
