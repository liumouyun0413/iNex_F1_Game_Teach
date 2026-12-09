#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一键姿态执行器（珞石 F1）：Int32 命令码 → 双臂 S 曲线运动到 pose_targets.yaml 里的关节姿态。

珞石的双臂指令是 /inex/servo_cmd 的 ServoJ 流，同一时刻只能有一个下发者，所以执行器不是独立节点，
而是点动服务端（gamepad_tcp_jog/tcp_frame_jog_node.py）进程里的一个 mixin：运动期间点动被挂起，
结束后 Placo / 规划器对齐到最后一帧指令。运动中每一步都检查 iNex 整机质心（com_guard），越界即刹停。

须在 _f1_rokae_bridge.attach() 之后导入；宿主类需是 F1RokaeTeleopController 的子类。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml

from f1_teleop.hardware.interface.inex_client import PART_LEFT_ARM, PART_RIGHT_ARM

_DEFAULT_CONFIG = Path(__file__).parent.resolve() / "pose_targets.yaml"
_ARMS = ("left_arm", "right_arm")


@dataclass
class PoseSettings:
    poses: Dict[int, np.ndarray] = field(default_factory=dict)      # 命令码 → 14 维 [左7, 右7]（驱动度）
    descriptions: Dict[int, str] = field(default_factory=dict)
    max_joint_speed_deg_s: float = 30.0
    min_duration_sec: float = 2.0
    rate_hz: float = 50.0
    com_worsen_tol_m: float = 0.005


def load_pose_settings(path: Optional[str] = None) -> PoseSettings:
    with open(path or _DEFAULT_CONFIG, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}
    s = PoseSettings()
    for key in ("max_joint_speed_deg_s", "min_duration_sec", "rate_hz", "com_worsen_tol_m"):
        if raw.get(key) is not None:
            setattr(s, key, float(raw[key]))
    for code, pose in (raw.get("poses") or {}).items():
        left, right = pose.get("left"), pose.get("right")
        if left is None or right is None or len(left) != 7 or len(right) != 7:
            raise ValueError(f"pose_targets.yaml: poses.{code} 需要 left/right 各 7 个关节角（度）")
        s.poses[int(code)] = np.array([*left, *right], dtype=float)
        s.descriptions[int(code)] = str(pose.get("description", ""))
    return s


class PoseExecutorMixin:
    def _init_pose_executor(self, settings: PoseSettings) -> None:
        self._pose_s = settings
        self._pose_com_state: Optional[str] = None      # 姿态运动期间的质心状态（其余时间为 None）

    def _on_pose_cmd(self, msg) -> None:
        code = int(msg.data)
        if code not in self._pose_s.poses:
            print(f"[Pose] 命令 {code} 未定义（gamepad_pose_ctl/pose_targets.yaml 的 poses），忽略")
            return
        if self._resetting.is_set():
            print(f"[Pose] 上一次姿态运动尚未结束，忽略命令 {code}")
            return
        self._resetting.set()
        threading.Thread(target=self._do_pose, args=(code,), name="pose", daemon=True).start()

    def _do_pose(self, code: int) -> None:
        try:
            target = self._pose_s.poses[code]
            print(f"[Pose] 命令 {code} {self._pose_s.descriptions.get(code, '')} → 双臂运动")
            bad = self._pose_limit_violations(target)
            if bad:
                print("[Pose] ❌ 姿态超出关节限位，拒绝执行：" + "；".join(bad))
                return
            self._streaming = False
            latched = self.com_guard is not None and self.com_guard.latched_stop
            if latched:
                # 质心 STOP 后驱动已 halt：重新进 ServoJ 才能运动（与 VR 遥操 X+Y 复位相同）
                for part in (PART_LEFT_ARM, PART_RIGHT_ARM):
                    self.inex.set_servo_mode(part)
            done = self._guarded_move(target)
            if self.arm.last_cmd_deg is not None:
                self._sync_to_robot_pose(self.arm.last_cmd_deg.copy())
            if not done:
                print("[Pose] 已中止，双臂保持在当前位置")
                return
            self._self_check(target)
            if latched:
                if self.com_guard.clear_latch():
                    self._com_state = "OK"
                    print("[CoM] 质心已回到安全区，停机闩锁解除")
                else:
                    print(f"[CoM] ❌ 质心仍在 warn 盒外 {np.round(self.com_guard.position, 3)}，保持停机；请检查腰部/负载后再发姿态命令")
            print("[Pose] 完成")
        except Exception as e:
            print(f"[Pose] 异常: {e!r}")
        finally:
            self._pose_com_state = None
            self._resetting.clear()

    def _pose_limit_violations(self, target: np.ndarray) -> List[str]:
        bad = []
        for k, arm in enumerate(_ARMS):
            lo, hi = (self.joint_map[arm].rad_to_deg(limit) for limit in self.arm_q_limits[arm])
            lo, hi = np.minimum(lo, hi), np.maximum(lo, hi)
            for j, q in enumerate(target[7 * k: 7 * k + 7]):
                if q < lo[j] - 1e-6 or q > hi[j] + 1e-6:
                    bad.append(f"{arm} j{j + 1}={q:.1f}° 不在 [{lo[j]:.1f}, {hi[j]:.1f}]")
        return bad

    def _guarded_move(self, target: np.ndarray) -> bool:
        """从真机当前反馈 S 曲线插值到目标；走完返回 True，被质心保护/停机打断返回 False。"""
        s, arm, guard = self._pose_s, self.arm, self.com_guard
        if not arm.has_state:
            print("[Pose] 无真机反馈，无法安全插值")
            return False
        start = arm.get_arm_state_deg()
        if not arm.servo_subscribed() and not arm.wait_servo_subscriber(3.0):
            return False
        travel = float(np.max(np.abs(target - start)))
        if travel < 1e-3:
            arm.last_cmd_deg = start
            return True
        duration = max(s.min_duration_sec, 1.5 * travel / s.max_joint_speed_deg_s)   # S 曲线峰值速度 = 1.5 × 平均速度
        steps = max(1, int(np.ceil(duration * s.rate_hz)))                           # 向上取整：峰值速度不超过上限
        dt = 1.0 / s.rate_hz

        started_ok, margin0 = True, 0.0
        if guard is not None:
            started_ok = guard.evaluate() == "OK"
            margin0 = guard.margin()[0]
        print(f"[Pose] S 曲线运动 {duration:.1f}s，最大关节行程 {travel:.1f}°"
              + ("" if started_ok else f"（起步时质心已不在 OK 区，距 warn 盒 {margin0 * 100:+.1f} cm：只要不继续变差就放行）"))

        prev = cmd = start
        next_t = time.perf_counter()
        for i in range(steps + 1):
            now = time.perf_counter()
            if now < next_t:
                time.sleep(next_t - now)
            if self._stop_event.is_set():
                return False
            if guard is not None:
                state, margin = guard.evaluate(), guard.margin()[0]
                self._pose_com_state = state
                if (started_ok and state != "OK") or (not started_ok and margin < margin0 - s.com_worsen_tol_m):
                    print(f"[Pose] ⚠️ 质心保护中止姿态运动：状态 {state}，距 warn 盒 {margin * 100:+.1f} cm（起步时 {margin0 * 100:+.1f} cm）")
                    self._brake(cmd, prev, dt)
                    return False
            t = i / steps
            prev, cmd = cmd, start + (target - start) * (3.0 * t * t - 2.0 * t * t * t)
            arm.publish_arm_cmd(cmd)
            next_t = time.perf_counter() + dt
        return True

    def _brake(self, cmd: np.ndarray, prev: np.ndarray, dt_move: float) -> None:
        """中止时按规划器加速度上限把速度减到 0 并停在 cmd（直接断流会让驱动一拍内刹停）。"""
        planner = self.arm.planner
        if planner is None:
            return
        planner.anchor(cmd)
        planner.vel = (cmd - prev) / dt_move
        planner._hold_pos = None
        for _ in range(int(0.5 / self.dt)):
            self.arm.publish_hold_cmd(self.dt)
            time.sleep(self.dt)
