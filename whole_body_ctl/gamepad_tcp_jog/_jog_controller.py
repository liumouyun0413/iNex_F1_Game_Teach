#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RokaeTcpJogController —— 双臂末端(TCP)点动的服务端控制器（珞石 F1，iNex ROS2）。

复用 VR 遥操控制器 F1RokaeTeleopController 的整条下发链路与保护
（Placo QP IK → ServoJ 规划器 → /inex/servo_cmd；质心 WARN/STOP、ServoJ 看门狗、关节限位、地面保护），
只把输入从 PICO 手柄位姿换成点动速度：

  每条臂维护一个“虚拟手柄位姿”，每个控制拍按点动速度积分一步后交给基类。
  基类把“手柄位姿相对锁存参考的增量”叠加到末端参考位姿上得到 IK 目标，所以虚拟位姿走多少、
  末端目标就走多少；质心 WARN 时基类的拒绝/重锚（离合打滑）对点动同样生效。

点动坐标系（jog_frame）：
  base  速度沿/绕整机 URDF 的 base_link 轴（+X 前 +Y 左 +Z 上），转动绕过 TCP 的 base_link 轴；
  tool  速度沿/绕末端（法兰）当前朝向的轴。
Placo 的世界系就是 URDF 根 link（base_link）。基类把腰/头关节固定在 URDF 零位，这里在每次点动会话开始前
把它们对齐到 /inex/joint_states 的反馈，腰不在零位时模型里的 base_link 方向仍与真机一致。

须在 _f1_rokae_bridge.attach() 之后导入。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

import meshcat.transformations as tf
import numpy as np

import _f1_rokae_bridge as bridge
from pose_executor import PoseExecutorMixin, PoseSettings

F1RokaeTeleopController, _ = bridge.attached()

_SIDE = {"left_arm": "left", "right_arm": "right"}
# 基类用角轴表示会话内的累计转角，180° 处会回绕；累计超过此值就把参考重锚到当前目标
_REBASE_ROT_RAD = np.deg2rad(60.0)
JOG_FRAMES = ("base", "tool")


@dataclass
class JogServerSettings:
    jog_topics: Dict[str, str]
    jog_frame: str = "base"
    cmd_timeout_s: float = 0.3
    home_on_start: bool = False
    max_speed_m_s: float = 0.15
    max_speed_rad_s: float = float(np.deg2rad(60.0))
    max_lead_m: float = 0.02
    max_lead_rad: float = float(np.deg2rad(8.0))
    safety_box_m: Dict[str, Dict[str, list]] = field(default_factory=dict)
    pose_topic: str = "/motion_ctl/whole_ctl"
    com_state_topic: str = "/gamepad/com_guard_state"


def _homogeneous(R: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    return T


def _rotvec_to_matrix(rotvec: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(rotvec))
    if angle < 1e-12:
        return np.eye(3)
    return tf.rotation_matrix(angle, rotvec / angle)[:3, :3]


def _rotation_angle(R: np.ndarray) -> float:
    return float(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))


def _limit_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v if n <= limit else v * (limit / n)


class JogCommand:
    """最近一条点动指令：线速度(m/s)、角速度(rad/s)（坐标系见 jog_frame）与接收时刻。"""

    def __init__(self, max_lin: float, max_ang: float) -> None:
        self._max_lin, self._max_ang = max_lin, max_ang
        self._value = (np.zeros(3), np.zeros(3), 0.0)

    def update(self, msg) -> None:
        """msg: geometry_msgs/Twist，linear 为 mm/s、angular 为 度/s（与天机版接口一致）。"""
        lin = np.array([msg.linear.x, msg.linear.y, msg.linear.z], dtype=float) * 1e-3
        ang = np.deg2rad([msg.angular.x, msg.angular.y, msg.angular.z])
        if not (np.all(np.isfinite(lin)) and np.all(np.isfinite(ang))):
            lin, ang = np.zeros(3), np.zeros(3)
        self._value = (_limit_norm(lin, self._max_lin), _limit_norm(ang, self._max_ang), time.monotonic())

    def get(self, timeout: float) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """超时未更新（客户端松开死人开关或断线）返回 None。"""
        lin, ang, stamp = self._value
        if stamp == 0.0 or time.monotonic() - stamp > timeout:
            return None
        return lin, ang


class _VirtualPose:
    """喂给基类的虚拟手柄位姿（世界系）；*_ref 是基类锁存参考时的值。"""

    def __init__(self) -> None:
        self.p = np.zeros(3)
        self.R = np.eye(3)
        self.p_ref = np.zeros(3)
        self.R_ref = np.eye(3)

    def latch(self) -> None:
        self.R = tf.quaternion_matrix(tf.quaternion_from_matrix(_homogeneous(self.R)))[:3, :3]   # 顺带重新正交化
        self.p_ref = self.p.copy()
        self.R_ref = self.R.copy()

    def pose7(self) -> np.ndarray:
        q = tf.quaternion_from_matrix(_homogeneous(self.R))       # (w, x, y, z)
        q = q / np.linalg.norm(q)
        return np.array([*self.p, q[1], q[2], q[3], q[0]])


class RokaeTcpJogController(PoseExecutorMixin, F1RokaeTeleopController):
    # 基类用“手柄每拍位移”判断质心 WARN 时操作者是否在回收；摇杆有死区、没有手抖，中性带取 5 mm/s
    WARN_HAND_EPS_M = 5e-5

    def __init__(self, cfg, settings: JogServerSettings, pose_settings: PoseSettings) -> None:
        if settings.jog_frame not in JOG_FRAMES:
            raise ValueError(f"server.jog_frame 应为 {JOG_FRAMES} 之一，得到 {settings.jog_frame!r}")
        super().__init__(cfg)
        self.s = settings
        arm_joints = {j for c in self.manipulator_config.values() for j in c["joint_names"]}
        self._body_joints = frozenset(self._get_joint_values_dict()) - arm_joints     # 腰 + 头
        self._body_q: Dict[str, float] = {}              # 最近一帧反馈（弧度）
        self.R_headset_world = np.eye(3)                 # 虚拟手柄位姿直接按世界系给出
        self._jog = {side: JogCommand(settings.max_speed_m_s, settings.max_speed_rad_s) for side in ("left", "right")}
        self._virt: Dict[str, _VirtualPose] = {}
        self._gripper_limiter = _NeverReady()            # 夹爪指令由 gamepad_gripper_ctl 直接发布
        self._note_at: Dict[str, float] = {}
        self._com_state_pub = None
        self._init_pose_executor(pose_settings)

    # ------------------------------------------------------------------ #
    # 初始化
    # ------------------------------------------------------------------ #
    def _robot_setup(self) -> None:
        from geometry_msgs.msg import Twist
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Int32, String

        super()._robot_setup()
        node = self.ros.node
        node.create_subscription(JointState, self.cfg.ros.joint_state_topic, self._on_body_state, qos_profile_sensor_data)
        for side, topic in self.s.jog_topics.items():
            node.create_subscription(Twist, topic, self._jog[side].update, 10)
        node.create_subscription(Int32, self.s.pose_topic, self._on_pose_cmd, 10)
        self._com_state_pub = node.create_publisher(String, self.s.com_state_topic, 10)
        self._pose_busy_pub = node.create_publisher(String, '/gamepad/arm_activity', 1)
        self._String = String
        frame = "base_link 系" if self.s.jog_frame == "base" else "末端系"
        print(f"[Jog] 点动接口 {self.s.jog_topics}（Twist：{frame} mm/s、度/s）| 姿态命令 {self.s.pose_topic} | "
              f"质心状态 {self.s.com_state_topic}")

    def _on_body_state(self, msg) -> None:
        self._body_q = {n: float(p) for n, p in zip(msg.name, msg.position) if n in self._body_joints}

    def _update_robot_state(self) -> None:
        """腰/头反馈 → Placo（基类持 _placo_lock 调用）。只在没有点动会话时做：会话中改腰，世界系目标会带着手臂去补偿。"""
        q_body = self._body_q
        if not q_body or any(ref is not None for ref in self.ref_ee_xyz.values()):
            return
        robot = self.placo_robot
        if all(abs(robot.get_joint(n) - q) < 1e-4 for n, q in q_body.items()):
            return
        for n, q in q_body.items():
            robot.set_joint(n, q)
        robot.update_kinematics()
        self.fixed_joints_task.set_joints(q_body)
        for name, config in self.manipulator_config.items():
            self.effector_task[name].T_world_frame = robot.get_T_world_frame(config["link_name"])

    def _check_feedback_inside_soft_limits(self) -> None:
        super()._check_feedback_inside_soft_limits()
        if not self.s.home_on_start:
            # 基类 _robot_setup 紧接着会 S 曲线运动到 home_pose_deg：把它换成当前反馈，启动时双臂不动
            self.home_pose_deg = self.arm.get_arm_state_deg().copy()
            print("[Setup] home_on_start=false：启动不回零位，Placo/规划器对齐到当前反馈")

    def _sync_to_robot_pose(self, arm_deg: np.ndarray) -> None:
        super()._sync_to_robot_pose(arm_deg)
        if self.arm is not None and self.arm.planner is not None:
            self.arm.planner._hold_pos = None            # anchor() 不清刹停快照；重新锚定后旧快照指向旧位置

    # ------------------------------------------------------------------ #
    # 输入：点动速度 → 虚拟手柄位姿
    # ------------------------------------------------------------------ #
    def _xr_watchdog(self) -> None:
        pass

    def _jog_idle(self) -> bool:
        if any(ref is not None for ref in self.ref_ee_xyz.values()):
            return False                                 # 基类还没处理完“松开”
        return self._resetting.is_set() or all(cmd.get(self.s.cmd_timeout_s) is None for cmd in self._jog.values())

    def _update_ik(self) -> None:
        # 空闲时不求解：否则 Placo 构型会在零空间慢漂（可操作度任务），而此时不下发，下次起步会把漂移一次发给真机
        if self._jog_idle():
            return
        super()._update_ik()

    def _read_arm_input(self, name: str) -> Tuple[bool, Optional[np.ndarray]]:
        if self._resetting.is_set():
            return False, None
        cmd = self._jog[_SIDE[name]].get(self.s.cmd_timeout_s)
        if cmd is None:
            self._virt.pop(name, None)
            return False, None
        return True, self._advance_virtual_pose(name, *cmd)

    def _advance_virtual_pose(self, name: str, lin: np.ndarray, ang: np.ndarray) -> np.ndarray:
        v = self._virt.setdefault(name, _VirtualPose())
        if self.ref_ee_xyz[name] is None or self.ref_controller_xyz[name] is None:
            v.latch()                                    # 基类本拍锁存参考（新会话 / 质心 WARN 重锚），增量为 0
            return v.pose7()

        T_target = np.asarray(self.effector_task[name].T_world_frame)
        p_target, R_target = T_target[:3, 3], T_target[:3, :3]
        ref_xyz = self.ref_ee_xyz[name]
        R_ref = tf.quaternion_matrix(self.ref_ee_quat[name])[:3, :3]
        clipped = np.linalg.norm(ref_xyz + (v.p - v.p_ref) - p_target) > 1e-5     # 基类的地面/工作空间保护改过目标
        if clipped or _rotation_angle(v.R @ v.R_ref.T) > _REBASE_ROT_RAD:
            self._rebase_to_target(name, T_target)
            v.latch()
            return v.pose7()

        # 点动速度 → 世界系(base_link)增量：base 直接用；tool 先按末端目标当前朝向转到世界系
        R_jog = R_target if self.s.jog_frame == "tool" else np.eye(3)
        cand_p = v.p + R_jog @ (lin * self.dt)
        cand_R = _rotvec_to_matrix(R_jog @ (ang * self.dt)) @ v.R

        new_xyz = self._clip_to_box(name, p_target, ref_xyz + (cand_p - v.p_ref))
        cand_p = v.p_ref + (new_xyz - ref_xyz)

        # 目标不得领先 Placo 末端太多：到关节限位/可达边界后 IK 跟不上，继续积分只会攒下要原路退回的余量
        ee_xyz, ee_quat = self._get_link_pose(self.manipulator_config[name]["link_name"])
        R_ee = tf.quaternion_matrix(ee_quat)[:3, :3]
        lead, lead_new = np.linalg.norm(p_target - ee_xyz), np.linalg.norm(new_xyz - ee_xyz)
        if lead_new > self.s.max_lead_m and lead_new > lead:
            cand_p = v.p
            self._note(name, f"末端跟不上目标（领先 {lead * 1e3:.0f} mm）：到关节限位/可达边界，该方向的平移被暂停")
        rot_lead = _rotation_angle(R_target @ R_ee.T)
        rot_lead_new = _rotation_angle(cand_R @ v.R_ref.T @ R_ref @ R_ee.T)
        if rot_lead_new > self.s.max_lead_rad and rot_lead_new > rot_lead:
            cand_R = v.R
            self._note(name, f"末端姿态跟不上目标（领先 {np.rad2deg(rot_lead):.0f}°）：到关节限位/可达边界，该方向的转动被暂停")

        v.p, v.R = cand_p, cand_R
        return v.pose7()

    def _rebase_to_target(self, name: str, T_target: np.ndarray) -> None:
        """把基类的末端参考重锚到当前目标、手柄参考置空（下一拍重新锁存）：目标不动，增量从零重新累计。"""
        self.ref_ee_xyz[name] = T_target[:3, 3].copy()
        self.ref_ee_quat[name] = tf.quaternion_from_matrix(T_target)
        self.ref_controller_xyz[name] = None
        self.ref_controller_quat[name] = None
        self._last_controller_xyz[name] = None
        self._reset_slew(name)

    def _clip_to_box(self, name: str, current: np.ndarray, new: np.ndarray) -> np.ndarray:
        """目标位置限位框（base_link 系）；当前已在框外的轴只允许不再往外走。"""
        box = self.s.safety_box_m.get(name)
        if not box:
            return new
        out = new.copy()
        for i, axis in enumerate("xyz"):
            lo, hi = box.get(axis) or (None, None)
            if lo is not None:
                out[i] = max(out[i], min(float(lo), current[i]))
            if hi is not None:
                out[i] = min(out[i], max(float(hi), current[i]))
        if not np.array_equal(out, new):
            self._note(name, f"末端目标到达限位框边界 {np.round(out, 3)} m（tcp_jog_config.yaml server.safety_box_m）")
        return out

    def _note(self, name: str, text: str) -> None:
        now = time.monotonic()
        if now - self._note_at.get(name, 0.0) > 2.0:
            self._note_at[name] = now
            print(f"[Jog] {name} {text}")

    # ------------------------------------------------------------------ #
    # 辅助线程：把质心状态发给底盘/腰部触发器
    # ------------------------------------------------------------------ #
    def _aux_update(self) -> None:
        super()._aux_update()
        if self._com_state_pub is None:
            return
        msg = self._String()
        if self.com_guard is None:
            msg.data = "DISABLED"
        else:
            msg.data = self._pose_com_state or self._com_state     # 姿态运动期间由姿态执行器评估质心
        self._com_state_pub.publish(msg)
        activity = self._String()
        activity.data = 'POSE' if self._resetting.is_set() else 'READY'
        self._pose_busy_pub.publish(activity)


class _NeverReady:
    def ready(self) -> bool:
        return False
