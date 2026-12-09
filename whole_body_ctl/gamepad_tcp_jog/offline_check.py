#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
offline_check.py —— 点动服务端的离线自检：不建 ROS 节点、不连真机。

用与服务端相同的配置构造控制器（只加载 Placo 模型），把下发对象换成内存里的假手臂（指令即反馈），
逐拍跑 IK + 下发逻辑，检查：点动方向/速度（base 系、tool 系）、另一臂不动、松开后不漂移、
起步无跳变、限位框、目标领先限幅、腰部反馈同步、一键姿态。质心保护/碰撞门需要真机话题，不在此检查。

运行环境同服务端（见 start_tcp_jog.sh：ROS + iNex + interface_20260623 + conda 环境）：
    python offline_check.py                       # 从 f1_teleop.yaml 的 home_pose 起步
    python offline_check.py --start-deg 113.9,55.7,-117.3,97.7,-26.1,2.1,23.4,-97.9,46.1,98.8,79.9,36.9,7.9,-31.3
返回码 0 = 全部通过。
"""

from __future__ import annotations

import argparse
import sys
from types import SimpleNamespace

import numpy as np

import tcp_frame_jog_node as node

ARMS = ("left_arm", "right_arm")
SIDE = {"left_arm": "left", "right_arm": "right"}
JOG_MM_S, JOG_DEG_S = 60.0, 30.0


def rotvec_deg(R: np.ndarray) -> np.ndarray:
    ang = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    if ang < 1e-9:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * np.sin(ang))
    return np.rad2deg(axis * ang)


def twist(lin=(0, 0, 0), ang=(0, 0, 0)) -> SimpleNamespace:
    return SimpleNamespace(linear=SimpleNamespace(x=lin[0], y=lin[1], z=lin[2]),
                           angular=SimpleNamespace(x=ang[0], y=ang[1], z=ang[2]))


def unit(i: int, value: float) -> tuple:
    v = [0.0, 0.0, 0.0]
    v[i] = value
    return tuple(v)


class FakeArm:
    """InexArmController 的替身：规划器照常工作，指令不发布、直接当作反馈。"""

    def __init__(self, planner, start_deg: np.ndarray) -> None:
        self.planner = planner
        self.has_state = True
        self.last_cmd_deg = None
        self.sent = []
        self._fb = np.asarray(start_deg, dtype=float).copy()
        planner.anchor(self._fb)

    def get_arm_state_deg(self) -> np.ndarray:
        return self._fb.copy()

    def publish_arm_cmd(self, arm_deg) -> bool:
        self.last_cmd_deg = np.asarray(arm_deg, dtype=float).copy()
        self._fb = self.last_cmd_deg.copy()
        self.sent.append(self.last_cmd_deg)
        return True

    def publish_planned_cmd(self, target_deg, dt: float) -> bool:
        return self.publish_arm_cmd(self.planner.step(target_deg, dt))

    def publish_hold_cmd(self, dt: float) -> bool:
        return self.publish_arm_cmd(self.planner.hold(dt))

    def anchor_planner(self, pos_deg=None) -> None:
        self.planner.anchor(self._fb if pos_deg is None else pos_deg)

    def servo_subscribed(self) -> bool:
        return True

    def publish_gripper_cmd(self, left: float, right: float) -> None:
        pass


class Bench:
    def __init__(self, ctrl, start_deg: np.ndarray) -> None:
        self.c = ctrl
        self.start = np.asarray(start_deg, dtype=float)
        ctrl.chassis = SimpleNamespace(publish=lambda: None)
        ctrl._ik_target_pub = SimpleNamespace(get_subscription_count=lambda: 0)
        self.failed = 0
        self.reset()

    def check(self, name: str, ok: bool, detail: str) -> None:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)
        self.failed += 0 if ok else 1

    def reset(self, body=None) -> None:
        """回到起步姿态：新的假手臂 + 规划器，Placo 双臂/腰对齐，无点动指令。"""
        from f1_teleop.hardware.interface import ServoJPlanner

        c = self.c
        pl = c.cfg.inex.servo_planner
        planner = ServoJPlanner(14, pl.vmax_deg_s, pl.amax_deg_s2, pl.tau_fast_sec, pl.tau_slow_sec, pl.gate_deg,
                                mode=getattr(pl, "mode", ServoJPlanner.MODE_CLAMP))
        c.arm = FakeArm(planner, self.start)
        c._apply_planner_position_limits()
        for side in SIDE.values():
            self._expire(side)
        c._virt.clear()
        c._streaming = False
        c._sw_hist.clear()
        c._sync_to_robot_pose(self.start)
        c._body_q = {n: 0.0 for n in c._body_joints} if body is None else dict(body)
        with c._placo_lock:
            c._update_robot_state()

    def _expire(self, side: str) -> None:
        self.c._jog[side]._value = (np.zeros(3), np.zeros(3), 0.0)

    def run(self, seconds: float, on_tick=None, **cmds) -> None:
        """跑 seconds 秒；cmds 形如 left=twist(...)，没给的臂视为指令超时（松开）。"""
        c = self.c
        for _ in range(int(round(seconds / c.dt))):
            for side in SIDE.values():
                if side in cmds:
                    c._jog[side].update(cmds[side])
                else:
                    self._expire(side)
            c._update_ik()
            c._send_command()
            if on_tick is not None:
                on_tick()

    def release(self, *sides: str) -> None:
        """松开死人开关：客户端发一帧零速度后停发，服务端再过 cmd_timeout_s 结束会话（这段时间目标不动，IK 收敛到目标）。"""
        self.run(self.c.s.cmd_timeout_s, **{side: twist() for side in sides})
        self.run(0.1)

    def ee(self, arm: str) -> np.ndarray:
        c = self.c
        with c._placo_lock:
            c.placo_robot.update_kinematics()
            return np.array(c.placo_robot.get_T_world_frame(c.manipulator_config[arm]["link_name"]))

    def target(self, arm: str) -> np.ndarray:
        return np.array(self.c.effector_task[arm].T_world_frame)

    def arm_q_deg(self, arm: str) -> np.ndarray:
        return np.rad2deg(self.c.get_arm_q(arm))

    def max_cmd_step_ratio(self) -> float:
        """下发序列里逐拍关节步长 / 规划器速度上限步长 的最大值（≤1 表示从未超速）。"""
        sent = np.array(self.c.arm.sent)
        if len(sent) < 2:
            return 0.0
        return float(np.max(np.abs(np.diff(sent, axis=0)) / (self.c.arm.planner.vmax * self.c.dt)))


# ---------------------------------------------------------------------- #
def check_idle(b: Bench) -> None:
    b.reset()
    q0 = b.c.placo_robot.state.q.copy()
    b.run(3.0)
    drift = float(np.max(np.abs(b.c.placo_robot.state.q - q0)))
    b.check("空闲不求解", drift == 0.0 and not b.c.arm.sent, f"3 s 无指令：Placo q 最大变化 {drift:.2e} rad，下发 {len(b.c.arm.sent)} 帧")


def check_axes(b: Bench, frame: str) -> None:
    c = b.c
    c.s.jog_frame = frame
    travel_s = 1.0
    for arm in ARMS:
        other = ARMS[1 - ARMS.index(arm)]
        for kind in ("lin", "ang"):
            for i in range(3):
                for sign in (1.0, -1.0):
                    b.reset()
                    T0, O0, q_other0 = b.ee(arm), b.ee(other), b.arm_q_deg(other)
                    speed = JOG_MM_S if kind == "lin" else JOG_DEG_S
                    cmd = twist(lin=unit(i, sign * speed)) if kind == "lin" else twist(ang=unit(i, sign * speed))
                    b.run(travel_s, **{SIDE[arm]: cmd})
                    first_step = float(np.max(np.abs(c.arm.sent[0] - b.start)))
                    b.release(SIDE[arm])
                    q_rel = b.arm_q_deg(arm)
                    b.run(2.0)
                    drift = float(np.max(np.abs(b.arm_q_deg(arm) - q_rel)))
                    T1, O1 = b.ee(arm), b.ee(other)
                    R_axes = T0[:3, :3] if frame == "tool" else np.eye(3)       # 点动坐标系的轴（世界系表示）
                    d_mm = R_axes.T @ (T1[:3, 3] - T0[:3, 3]) * 1e3
                    w_deg = R_axes.T @ rotvec_deg(T1[:3, :3] @ T0[:3, :3].T)
                    expect = speed * (travel_s - c.dt)                           # 第一拍用于锁存参考
                    main, off = (d_mm, w_deg) if kind == "lin" else (w_deg, d_mm)
                    along = sign * main[i]
                    cross = float(np.linalg.norm(np.delete(main, i)))
                    unit_s = "mm" if kind == "lin" else "°"
                    tol = (1.0, 1.0, 0.3) if kind == "lin" else (0.5, 0.5, 1.0)  # 主轴误差 / 串轴 / 另一类量
                    other_mm = float(np.linalg.norm(O1[:3, 3] - O0[:3, 3]) * 1e3)
                    other_deg = float(np.max(np.abs(b.arm_q_deg(other) - q_other0)))
                    ratio = b.max_cmd_step_ratio()
                    ok = (abs(along - expect) < tol[0] and cross < tol[1] and float(np.linalg.norm(off)) < tol[2]
                          and other_mm < 0.5 and other_deg < 0.05 and drift < 0.01 and first_step < 0.5 and ratio <= 1.0 + 1e-6)
                    axis = "xyz"[i]
                    b.check(f"{frame} 系 {arm} {'平移' if kind == 'lin' else '转动'} {'+' if sign > 0 else '-'}{axis}", ok,
                            f"主轴 {along:6.1f}{unit_s}（期望 {expect:.1f}）串轴 {cross:.2f}{unit_s} | "
                            f"{'姿态变化' if kind == 'lin' else 'TCP 位移'} {np.linalg.norm(off):.2f}{'°' if kind == 'lin' else 'mm'} | "
                            f"另一臂 {other_mm:.2f} mm/{other_deg:.3f}° | 松开后 2 s 漂移 {drift:.4f}° | "
                            f"首帧步长 {first_step:.3f}° | 指令速度/上限 {ratio:.2f}")
    c.s.jog_frame = "base"


def check_both_arms(b: Bench) -> None:
    b.reset()
    T0 = {a: b.ee(a) for a in ARMS}
    cmd = twist(lin=(0, 0, JOG_MM_S))
    b.run(1.0, left=cmd, right=cmd)
    b.release("left", "right")
    dz = {a: float((b.ee(a)[2, 3] - T0[a][2, 3]) * 1e3) for a in ARMS}
    expect = JOG_MM_S * (1.0 - b.c.dt)
    b.check("双臂同时 +z", all(abs(v - expect) < 1.0 for v in dz.values()),
            f"左 {dz['left_arm']:.1f} mm 右 {dz['right_arm']:.1f} mm（期望 {expect:.1f}）")


def check_rotation_rebase(b: Bench) -> None:
    """连续转 90°，跨过 60° 的参考重锚点：不应有跳变。"""
    c = b.c
    b.reset()
    arm = "left_arm"
    T0 = b.ee(arm)
    prev = [T0]
    worst = [0.0]

    def on_tick() -> None:
        T = b.ee(arm)
        worst[0] = max(worst[0], float(np.linalg.norm(rotvec_deg(T[:3, :3] @ prev[0][:3, :3].T))))
        prev[0] = T

    b.run(3.0, on_tick=on_tick, left=twist(ang=(0, 0, JOG_DEG_S)))
    b.release("left")
    T1 = b.ee(arm)
    total = rotvec_deg(T1[:3, :3] @ T0[:3, :3].T)
    pos = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]) * 1e3)
    step = JOG_DEG_S * c.dt
    ratio = b.max_cmd_step_ratio()
    b.check("连续转动跨重锚点", worst[0] < 3.0 * step and ratio <= 1.0 + 1e-6,
            f"绕 +z 指令 {JOG_DEG_S * 3.0:.0f}°，实际转过 {np.linalg.norm(total):.1f}°（到关节限位会被暂停），TCP 位移 {pos:.1f} mm | "
            f"单拍最大转角 {worst[0]:.3f}°（名义 {step:.3f}°）| 指令速度/上限 {ratio:.2f}")


def check_safety_box(b: Bench) -> None:
    c = b.c
    box = (c.s.safety_box_m.get("left_arm") or {}).get("y")
    if not box or box[0] is None:
        print("[SKIP] 限位框：tcp_jog_config.yaml 未设 left_arm.y 下限")
        return
    b.reset()
    y0 = float(b.ee("left_arm")[1, 3])
    low = [y0, y0]

    def on_tick() -> None:
        low[0] = min(low[0], float(b.ee("left_arm")[1, 3]))
        low[1] = min(low[1], float(b.target("left_arm")[1, 3]))

    b.run(max(2.0, (y0 - box[0]) / (JOG_MM_S * 1e-3) + 2.0), on_tick=on_tick, left=twist(lin=(0, -JOG_MM_S, 0)))
    reached = low[0] < box[0] + 0.005
    b.check("限位框（左臂 y 下限）", low[1] >= box[0] - 1e-6 and low[0] >= box[0] - 0.003,
            f"起步 y={y0:.3f}，向右点动：目标最低 y={low[1]:.4f}，末端最低 y={low[0]:.4f}（下限 {box[0]}）"
            + ("" if reached else "；末端在到框之前已被关节限位/可达边界挡住"))


def check_lead_limit(b: Bench) -> None:
    c = b.c
    b.reset()
    arm = "left_arm"
    worst = [0.0]

    def on_tick() -> None:
        worst[0] = max(worst[0], float(np.linalg.norm(b.target(arm)[:3, 3] - b.ee(arm)[:3, 3])))

    v = c.s.max_speed_m_s * 1e3
    b.run(15.0, on_tick=on_tick, left=twist(lin=(v, 0, 0)))
    x_far = float(b.ee(arm)[0, 3])
    j4_far = float(b.arm_q_deg(arm)[3])
    xs = [x_far]
    b.run(4.0, on_tick=lambda: xs.append(float(b.ee(arm)[0, 3])), left=twist(lin=(-JOG_MM_S, 0, 0)))
    n = int(round(0.5 / c.dt))
    per_half_s = -np.diff(np.array(xs[::n])) * 1e3            # 反向后每 0.5 s 的退回量
    nominal = JOG_MM_S * 0.5
    ratio = b.max_cmd_step_ratio()
    # 推到头时肘部接近伸直（奇异位形），Placo QP 刚反向时径向退回很慢，之后恢复并小幅追赶；
    # 这里只要求：领先量有界、4 s 内恢复到名义速度、追赶不超过名义的 1.6 倍。
    b.check("目标领先限幅", worst[0] <= c.s.max_lead_m + 0.001 and per_half_s[-1] > 0.8 * nominal
            and float(np.max(per_half_s)) < 1.6 * nominal and ratio <= 1.0 + 1e-6,
            f"向前 {v:.0f} mm/s 推 15 s（超出可达范围）：末端停在 x={x_far:.3f} m（肘 J4={j4_far:.1f}°），目标最大领先 {worst[0] * 1e3:.1f} mm"
            f"（上限 {c.s.max_lead_m * 1e3:.0f}）| 反向 {JOG_MM_S:.0f} mm/s 后每 0.5 s 退回 {np.round(per_half_s, 1)} mm"
            f"（名义 {nominal:.0f}）| 指令速度/上限 {ratio:.2f}")


def check_body_sync(b: Bench) -> None:
    c = b.c
    names = sorted(c._body_joints)
    if not names:
        print("[SKIP] 腰部同步：模型里没有非臂关节")
        return
    body = {n: (0.25 if k % 2 == 0 else -0.2) for k, n in enumerate(names)}
    b.reset()
    T_zero = b.ee("left_arm")
    b.reset(body=body)
    T0, q_r0 = b.ee("left_arm"), b.arm_q_deg("right_arm")
    moved = float(np.linalg.norm(T0[:3, 3] - T_zero[:3, 3]))
    b.run(1.0, left=twist(lin=(JOG_MM_S, 0, 0)))
    first_step = float(np.max(np.abs(c.arm.sent[0] - b.start)))
    synced = max(abs(c.placo_robot.get_joint(n) - q) for n, q in body.items())
    # 会话中腰部反馈再变：模型应保持不变，直到会话结束
    c._body_q = {n: 0.0 for n in names}
    b.run(0.2, left=twist(lin=(JOG_MM_S, 0, 0)))
    held = max(abs(c.placo_robot.get_joint(n) - q) for n, q in body.items())
    c._body_q = dict(body)
    b.release("left")
    T1 = b.ee("left_arm")
    d_mm = (T1[:3, 3] - T0[:3, 3]) * 1e3
    expect = JOG_MM_S * (1.2 - c.dt)
    other_deg = float(np.max(np.abs(b.arm_q_deg("right_arm") - q_r0)))
    ok = (synced < 1e-6 and held < 1e-6 and moved > 0.01 and first_step < 0.5 and abs(d_mm[0] - expect) < 1.0
          and float(np.linalg.norm(d_mm[1:])) < 1.0 and other_deg < 0.05)
    b.check("腰/头反馈同步", ok,
            f"{len(names)} 个非臂关节设为 ±0.2 rad：模型与反馈最大差 {synced:.1e} rad，末端世界位置随之变化 {moved * 1e3:.0f} mm | "
            f"起步首帧步长 {first_step:.3f}° | base +x 点动：x {d_mm[0]:.1f} mm（期望 {expect:.1f}）串轴 {np.linalg.norm(d_mm[1:]):.2f} mm | "
            f"会话中反馈再变模型保持（差 {held:.1e}）| 另一臂 {other_deg:.3f}°")


def check_pose(b: Bench) -> None:
    """一键姿态：从起步姿态 S 曲线到命令码最小的姿态（按真实节拍运行，耗时 = 运动时长），之后点动仍正常。"""
    c = b.c
    if not c._pose_s.poses:
        print("[SKIP] 一键姿态：pose_targets.yaml 未定义姿态")
        return
    code = min(c._pose_s.poses)
    target = c._pose_s.poses[code]
    b.reset()
    c._resetting.set()
    c._do_pose(code)
    sent = np.array(c.arm.sent)
    peak = float(np.max(np.abs(np.diff(sent, axis=0))) * c._pose_s.rate_hz) if len(sent) > 1 else 0.0
    end_err = float(np.max(np.abs(c.arm.last_cmd_deg - target)))
    placo_err = float(np.max(np.abs(np.concatenate([b.arm_q_deg(a) for a in ARMS]) - target)))
    n0 = len(c.arm.sent)
    T0 = b.ee("left_arm")
    b.run(1.0, left=twist(lin=(0, 0, JOG_MM_S)))
    jump = float(np.max(np.abs(c.arm.sent[n0] - target)))
    b.release("left")
    dz = float((b.ee("left_arm")[2, 3] - T0[2, 3]) * 1e3)
    expect = JOG_MM_S * (1.0 - c.dt)
    ok = (not c._resetting.is_set() and end_err < 1e-6 and placo_err < 1e-6 and peak <= c._pose_s.max_joint_speed_deg_s + 1e-6
          and jump < 0.5 and abs(dz - expect) < 1.0)
    b.check(f"一键姿态 {code}", ok,
            f"最大关节行程 {np.max(np.abs(target - b.start)):.1f}°，下发 {len(sent)} 帧，峰值速度 {peak:.1f}°/s（上限 {c._pose_s.max_joint_speed_deg_s:.0f}）| "
            f"终点误差 {end_err:.1e}°，Placo 对齐误差 {placo_err:.1e}° | 之后点动 +z：首帧步长 {jump:.3f}°，位移 {dz:.1f} mm（期望 {expect:.1f}）")


def main() -> int:
    own = argparse.ArgumentParser(add_help=False)
    own.add_argument("--start-deg", default=None, help="起步姿态：14 个驱动角（度，左 7 + 右 7，逗号分隔）；默认 home_pose")
    opts, rest = own.parse_known_args()
    sys.argv[1:] = rest
    ctrl = node.build_controller(node.parse_args("点动服务端离线自检（不连真机）"))
    start = ctrl.home_pose_deg if opts.start_deg is None else np.array([float(v) for v in opts.start_deg.split(",")])
    if start.shape != (14,):
        raise SystemExit("--start-deg 需要 14 个值")

    b = Bench(ctrl, start)
    print(f"\n===== 离线自检：起步姿态 L={np.round(start[:7], 1)} R={np.round(start[7:], 1)} =====")
    for arm in ARMS:
        T = b.ee(arm)
        print(f"{arm} 末端（base_link 系）xyz = {np.round(T[:3, 3], 3)} m，法兰 z 轴朝向 = {np.round(T[:3, 2], 2)}")
    check_idle(b)
    check_axes(b, "base")
    check_axes(b, "tool")
    check_both_arms(b)
    check_rotation_rebase(b)
    check_safety_box(b)
    check_lead_limit(b)
    check_body_sync(b)
    check_pose(b)
    print(f"\n===== {'全部通过' if b.failed == 0 else f'{b.failed} 项未通过'} =====")
    return 1 if b.failed else 0


if __name__ == "__main__":
    sys.exit(main())
