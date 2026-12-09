#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
_gamepad_reader.py
==================
使用 pygame.joystick 读取全量手柄数据的线程安全读取器。

功能
----
- 后台线程持续采集手柄的全部按钮 / 摇杆轴 / D-pad(Hat) 状态
- 支持热插拔 / 延迟开机：接收器插入后即可运行，遥控器开机后自动接管
- 通过 ``get_state()`` 返回最新一帧的完整快照（GamepadState）
- 检测退出按键 rising edge，触发 ``set_exit_callback(fn)`` 注册的回调
- 检测按键 rising edge，触发 ``set_button_edge_callback(fn)`` 便于打印未映射按钮

设计意图
--------
- 只负责「读取」：把全部原始状态如实透出，不做任何映射与语义解析
- 映射逻辑放到 _gamepad_remapper，以便替换/扩展
- 与 joy_control/_joy_gamesir.py 保持风格一致
"""

from __future__ import annotations

import os
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

# 保证子目录可用平铺式导入
sys.path.insert(0, str(Path(__file__).parent.resolve()))

import _gamepad_config as gpc  # noqa: E402


__all__ = ["GamepadState", "GamepadReader"]


# ============================================================
#  状态快照
# ============================================================

@dataclass
class GamepadState:
    """
    手柄一帧完整状态快照（线程安全副本）。

    Attributes
    ----------
    connected : 是否有设备连接
    name      : 手柄产品名（仅连接时有效）
    buttons   : List[int]，每个按钮的 0/1 状态，长度 = 按钮数
    axes      : List[float]，每个轴的 -1.0~1.0 值，长度 = 轴数
    hats      : List[Tuple[int, int]]，每个 hat 的 (dx, dy)，长度 = hat 数
    ts        : 采样时间戳（time.time()）
    """
    connected: bool                    = False
    name:      str                     = ""
    buttons:   List[int]               = field(default_factory=list)
    axes:      List[float]             = field(default_factory=list)
    hats:      List[Tuple[int, int]]   = field(default_factory=list)
    ts:        float                   = 0.0


# ============================================================
#  读取器
# ============================================================

class GamepadReader:
    """
    pygame.joystick 全量数据后台读取器。

    使用方式
    --------
        reader = GamepadReader(device_index=0)
        reader.set_exit_callback(shutdown_fn)
        reader.start()
        while running:
            state = reader.get_state()
            # ...
        reader.stop()
    """

    # 未连接时的重探测间隔（秒）
    _PROBE_INTERVAL = 2.0
    # 打印全量数据的节流间隔（秒）
    _DATA_PRINT_INTERVAL = 1.0
    # 设备活性检测间隔（秒）：检查 device_path 是否仍然有效
    _ALIVE_CHECK_INTERVAL = 1.0
    # 数据停滞超时（秒）：连续 N 秒数据完全不变视为断开
    _STALE_DATA_TIMEOUT = 5.0

    def __init__(
        self,
        device_index: int = 0,
        device_name:  str = "",
        device_guid:  str = "",
        device_path:  str = "",
        headless:     bool = False,
    ) -> None:
        """
        Parameters
        ----------
        device_index : 当 name / guid 均未命中时的兜底索引。
        device_name  : 手柄产品名子串（忽略大小写），不为空时优先按名字匹配。
        device_guid  : SDL2 GUID（精确匹配），不为空时优先级最高。
        device_path  : Linux 固定设备路径（如 /dev/input/by-id/xxx-joystick），
                       不为空时通过 SDL_JOYSTICK_DEVICE 环境变量强制 SDL2 从此路径加载。
        headless     : 无头环境（机器人/服务器）时设为 True，自动设置 SDL 驱动为 dummy。
        """
        # ── 无头环境适配：必须在 import pygame 之前设置 ──
        self._headless = headless
        if headless:
            os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
            os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
            print("[GamepadReader] headless=True → SDL_VIDEODRIVER=dummy")

        # ── 保存 device_path 配置（原始值，不随存在性清空） ──
        self._device_path_cfg = (device_path or "").strip()

        # ── 设置初始 SDL 环境变量 ──
        self._setup_sdl_device_env()

        try:
            import pygame
        except ImportError as exc:
            raise ImportError("需要 pygame 库：pip install pygame") from exc

        self._pygame = pygame
        self._device_index = int(device_index)
        self._device_name  = (device_name or "").strip()
        self._device_guid  = (device_guid or "").strip()

        pygame.init()
        pygame.joystick.init()

        # pygame Joystick 对象
        self._joy = None
        self._connected = False

        # 尝试立即连接（可能失败，不抛异常）
        self._try_connect()
        if not self._connected:
            print(
                "[GamepadReader] 未检测到手柄（接收器可能已插入但遥控器未开机）\n"
                "                将在后台持续等待遥控器上线..."
            )

        # 状态缓存（用锁保护）
        self._state_lock = threading.Lock()
        self._state = GamepadState()

        # 按钮上升沿检测缓存
        self._button_prev: Dict[int, int] = {}

        # 回调
        self._exit_cb:       Optional[Callable[[], None]]    = None
        self._btn_edge_cb:   Optional[Callable[[int], None]] = None

        # 线程
        self._running = False
        self._thread:  Optional[threading.Thread] = None

        # 数据活性追踪
        self._last_data_change_t = time.time()
        self._last_axes_snapshot: List[float] = []

    # ---- 连接管理 ----

    def _setup_sdl_device_env(self) -> None:
        """
        根据 device_path 配置设置/清除 SDL_JOYSTICK_DEVICE 环境变量。
        每次重连前都调用，确保 SDL2 能感知设备文件的出现/消失。
        """
        if not self._device_path_cfg:
            return
        if os.path.exists(self._device_path_cfg):
            os.environ["SDL_JOYSTICK_DEVICE"] = self._device_path_cfg
            print(
                f"[GamepadReader] device_path={self._device_path_cfg!r} "
                f"→ SDL_JOYSTICK_DEVICE 已设置"
            )
        else:
            # 设备文件暂不存在（遥控器可能关机），清除环境变量避免 SDL2 报错
            os.environ.pop("SDL_JOYSTICK_DEVICE", None)
            print(
                f"[GamepadReader] device_path={self._device_path_cfg!r} "
                f"当前不存在，等待设备上线..."
            )

    def _is_device_path_alive(self) -> bool:
        """
        检查 device_path 对应的设备文件是否仍然存在且可读。
        用于在已连接状态下检测遥控器是否掉线。
        如果未配置 device_path，返回 True（不做此检测）。
        """
        if not self._device_path_cfg:
            return True
        return os.path.exists(self._device_path_cfg)

    def _full_reinit_pygame(self) -> None:
        """
        完全重初始化 pygame + SDL，使 SDL2 重新打开设备文件。
        解决遥控器关机/重连/模式切换后 SDL 持有旧 fd 导致数据不更新的问题。
        """
        try:
            if self._joy is not None:
                self._joy.quit()
                self._joy = None
        except Exception:
            pass
        try:
            self._pygame.joystick.quit()
        except Exception:
            pass
        try:
            self._pygame.quit()
        except Exception:
            pass

        # 重新设置 SDL 设备环境变量
        self._setup_sdl_device_env()

        # 完全重新初始化 pygame
        self._pygame.init()
        self._pygame.joystick.init()

    @staticmethod
    def _safe_get_guid(joy) -> str:
        """
        pygame 2.x 提供 Joystick.get_guid()；pygame 1.x 无此 API。
        任何异常都回退为空字符串，不影响主流程。
        """
        try:
            return str(joy.get_guid())
        except Exception:
            return ""

    def _pick_device_index(self) -> int:
        """
        枚举当前所有已连接手柄，按优先级选中一个：
            1. 当 self._device_guid 非空：精确匹配 GUID（忽略大小写）
            2. 当 self._device_name 非空：name 包含子串（忽略大小写）
            3. 回退：min(self._device_index, n - 1)

        返回选中的 joystick 索引；若 count==0 返回 -1。
        同时把枚举到的 name / guid 打印出来，方便用户拷到 YAML。
        """
        n = self._pygame.joystick.get_count()
        if n == 0:
            return -1

        # 预先初始化所有 joystick 才能拿 name/guid
        joys = []
        for i in range(n):
            try:
                j = self._pygame.joystick.Joystick(i)
                j.init()
            except Exception as exc:
                print(f"[GamepadReader] 枚举 #{i} 初始化失败: {exc}")
                joys.append(None)
                continue
            joys.append(j)
            name = ""
            try:
                name = j.get_name()
            except Exception:
                pass
            guid = self._safe_get_guid(j)
            print(f"[GamepadReader] 枚举 #{i} name={name!r} guid={guid!r}")

        want_guid = self._device_guid.lower()
        want_name = self._device_name.lower()

        # 1) GUID 精确匹配
        if want_guid:
            for i, j in enumerate(joys):
                if j is None:
                    continue
                if self._safe_get_guid(j).lower() == want_guid:
                    print(f"[GamepadReader] → 匹配 GUID 命中 #{i}")
                    return i
            print(
                f"[GamepadReader] 警告：device_guid={self._device_guid!r} 未匹配到任何手柄"
            )

        # 2) name 子串匹配（忽略大小写）
        if want_name:
            for i, j in enumerate(joys):
                if j is None:
                    continue
                try:
                    nm = j.get_name().lower()
                except Exception:
                    nm = ""
                if want_name in nm:
                    print(f"[GamepadReader] → 匹配 name 命中 #{i}")
                    return i
            print(
                f"[GamepadReader] 警告：device_name={self._device_name!r} 未包含于任何手柄名"
            )

        # 3) 回退到 device_index
        fallback = max(0, min(self._device_index, n - 1))
        if want_guid or want_name:
            print(f"[GamepadReader] → 回退到 device_index={fallback}")
        return fallback

    def _try_connect(self) -> bool:
        """
        尝试连接手柄。成功返回 True，失败返回 False（不抛异常）。

        流程：
        1. 如果配置了 device_path，先检查路径是否存在，不存在直接返回 False
        2. 做完整的 pygame reinit（释放旧 fd → 重设环境变量 → 重新初始化）
        3. 按 device_guid / device_name / device_index 优先级匹配
        """
        try:
            # ── 设备路径存在性检查 ──
            if self._device_path_cfg and not os.path.exists(self._device_path_cfg):
                if self._connected:
                    print(
                        f"[GamepadReader] device_path={self._device_path_cfg!r} "
                        f"已消失 → 手柄断开"
                    )
                self._connected = False
                self._joy = None
                return False

            # ── 完整重初始化 pygame/SDL（确保 SDL2 重新打开设备文件） ──
            self._full_reinit_pygame()

            n = self._pygame.joystick.get_count()
            if n == 0:
                if self._connected:
                    print("[GamepadReader] 手柄已断开，等待重新连接...")
                self._connected = False
                self._joy = None
                return False

            idx = self._pick_device_index()
            if idx < 0:
                self._connected = False
                self._joy = None
                return False

            self._joy = self._pygame.joystick.Joystick(idx)
            self._joy.init()
            self._connected = True
            self._button_prev = {
                i: 0 for i in range(self._joy.get_numbuttons())
            }
            # 重置活性追踪
            self._last_data_change_t = time.time()
            self._last_axes_snapshot = []
            print(
                f"[GamepadReader] 手柄已连接: {self._joy.get_name()!r} "
                f"| guid={self._safe_get_guid(self._joy)!r} "
                f"| idx={idx} "
                f"| 按钮数={self._joy.get_numbuttons()} "
                f"| 轴数={self._joy.get_numaxes()} "
                f"| Hat数={self._joy.get_numhats()}"
            )
            return True
        except Exception as exc:
            print(f"[GamepadReader] _try_connect 异常: {exc}")
            self._connected = False
            self._joy = None
            return False

    # ---- 公共接口 ----

    def set_exit_callback(self, fn: Callable[[], None]) -> None:
        """设置退出按键 rising edge 触发的回调（无参）。"""
        self._exit_cb = fn

    def set_button_edge_callback(self, fn: Callable[[int], None]) -> None:
        """
        设置按键 rising edge 触发的回调（参数：button_index）。

        主要用途：便于运行时把未映射按钮 index 打印出来辅助调优。
        与业务无关，重映射逻辑不依赖该回调。
        """
        self._btn_edge_cb = fn

    def get_state(self) -> GamepadState:
        """
        返回最近一帧的完整状态快照（浅拷贝）。线程安全。
        """
        with self._state_lock:
            # 复制字段，避免调用方持有内部引用后被后续帧修改
            return GamepadState(
                connected=self._state.connected,
                name=self._state.name,
                buttons=list(self._state.buttons),
                axes=list(self._state.axes),
                hats=list(self._state.hats),
                ts=self._state.ts,
            )

    def is_connected(self) -> bool:
        """是否有手柄连接。"""
        return self._connected

    def start(self) -> None:
        """启动后台读取线程（无论手柄是否已连接都会启动，未连接时等待热插拔）。"""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(
            target=self._loop, daemon=True, name="gamepad_reader",
        )
        self._thread.start()
        if self._connected:
            print(f"[GamepadReader] 读取线程已启动（{gpc.JOY_POLL_HZ:.0f} Hz）")
        else:
            print(
                f"[GamepadReader] 读取线程已启动，等待遥控器上线..."
                f"（每 {self._PROBE_INTERVAL:.0f}s 探测一次）"
            )

    def stop(self) -> None:
        """停止读取线程并释放 pygame 资源。"""
        self._running = False
        try:
            if self._joy is not None:
                self._joy.quit()
        except Exception:
            pass
        try:
            self._pygame.joystick.quit()
            self._pygame.quit()
        except Exception:
            pass

    # ---- 内部实现 ----

    def _check_data_alive(self, axes: List[float], t0: float) -> bool:
        """
        检测数据是否仍在更新。如果连续 _STALE_DATA_TIMEOUT 秒轴数据
        完全不变（精度 1e-4），认为设备可能已失联。

        返回 True 表示数据正常，False 表示数据停滞需要重连。
        """
        # 与上次快照比较
        if self._last_axes_snapshot:
            changed = False
            for a, b in zip(axes, self._last_axes_snapshot):
                if abs(a - b) > 1e-4:
                    changed = True
                    break
            if changed:
                self._last_data_change_t = t0
        else:
            # 首帧
            self._last_data_change_t = t0

        self._last_axes_snapshot = list(axes)

        # 超时判定
        if t0 - self._last_data_change_t > self._STALE_DATA_TIMEOUT:
            # 额外确认：设备文件是否仍存在
            if self._device_path_cfg and not os.path.exists(self._device_path_cfg):
                print(
                    f"[GamepadReader] 数据停滞 {self._STALE_DATA_TIMEOUT:.0f}s "
                    f"且 device_path 已消失 → 视为断开"
                )
                return False
        return True

    def _loop(self) -> None:
        """后台读取循环：采样全量数据 → 更新 state → 上升沿回调。"""
        dt = 1.0 / max(gpc.JOY_POLL_HZ, 1.0)
        last_probe_t = 0.0
        last_print_t = 0.0
        last_alive_check_t = 0.0

        while self._running:
            t0 = time.time()

            # ── 未连接：定期探测 ──
            if not self._connected:
                if t0 - last_probe_t >= self._PROBE_INTERVAL:
                    self._try_connect()
                    last_probe_t = t0
                # 未连接时清空状态但保留 connected=False，避免消费方误读
                with self._state_lock:
                    self._state = GamepadState(
                        connected=False, name="", ts=t0
                    )
                time.sleep(0.1)
                continue

            # ── 设备路径活性检查（每 _ALIVE_CHECK_INTERVAL 秒一次） ──
            if t0 - last_alive_check_t >= self._ALIVE_CHECK_INTERVAL:
                last_alive_check_t = t0
                if not self._is_device_path_alive():
                    print(
                        f"[GamepadReader] device_path 已消失 → "
                        f"标记断开，等待遥控器重新上线"
                    )
                    self._connected = False
                    self._joy = None
                    with self._state_lock:
                        self._state = GamepadState(connected=False, ts=t0)
                    continue

            # ── 已连接：采样全量数据 ──
            try:
                self._pygame.event.pump()
                nbtn  = self._joy.get_numbuttons()
                naxes = self._joy.get_numaxes()
                nhats = self._joy.get_numhats()

                buttons = [int(self._joy.get_button(i)) for i in range(nbtn)]
                axes    = [float(self._joy.get_axis(i)) for i in range(naxes)]
                hats    = [tuple(self._joy.get_hat(i)) for i in range(nhats)]  # type: ignore

                # 数据活性检测
                if not self._check_data_alive(axes, t0):
                    self._connected = False
                    self._joy = None
                    with self._state_lock:
                        self._state = GamepadState(connected=False, ts=t0)
                    continue

                # 写入共享状态
                with self._state_lock:
                    self._state = GamepadState(
                        connected=True,
                        name=self._joy.get_name(),
                        buttons=buttons,
                        axes=axes,
                        hats=hats,  # type: ignore[arg-type]
                        ts=t0,
                    )

                # 节流打印全量数据（每秒一次），便于校准映射
                if t0 - last_print_t >= self._DATA_PRINT_INTERVAL:
                    axes_round = [round(v, 3) for v in axes]
                    # print(
                    #     f"[JoyData] 按钮={buttons} 轴={axes_round} Hat={hats}"
                    # )
                    last_print_t = t0

                # 按钮上升沿：退出键 & 通用回调
                for idx in range(nbtn):
                    prev = self._button_prev.get(idx, 0)
                    now  = buttons[idx]
                    if prev == 0 and now == 1:
                        # 退出键
                        if idx == gpc.EXIT_BUTTON_INDEX:
                            print(
                                f"[GamepadReader] 按下退出键 idx={idx}，程序退出..."
                            )
                            if self._exit_cb is not None:
                                try:
                                    self._exit_cb()
                                except Exception as cb_exc:
                                    print(f"[GamepadReader] 退出回调异常: {cb_exc}")
                            self._running = False
                            return
                        # 通用上升沿回调（打印/调试）
                        if self._btn_edge_cb is not None:
                            try:
                                self._btn_edge_cb(idx)
                            except Exception as cb_exc:
                                print(f"[GamepadReader] 按钮回调异常: {cb_exc}")
                    self._button_prev[idx] = now

            except Exception as exc:
                # 读取异常通常意味着手柄断开
                print(f"[GamepadReader] 读取异常（手柄可能断开）: {exc}")
                self._connected = False
                self._joy = None
                with self._state_lock:
                    self._state = GamepadState(connected=False, ts=t0)
                continue

            # 定频休眠
            sleep_t = dt - (time.time() - t0)
            if sleep_t > 0:
                time.sleep(sleep_t)
