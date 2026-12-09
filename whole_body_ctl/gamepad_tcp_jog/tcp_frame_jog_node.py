#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tcp_frame_jog_node.py —— 珞石 F1 双臂末端(TCP)点动接口的服务端（同时执行一键姿态）。

接口
----
  /motion_ctl/{left,right}_arm/tcp_jog        geometry_msgs/Twist
      linear.x/y/z  = TCP 平移速度，mm/s
      angular.x/y/z = 绕过 TCP 的轴的旋转速度，度/s
      坐标系由 tcp_jog_config.yaml 的 server.jog_frame 决定：
        base（默认）= 整机 URDF 的 base_link（+X 前 +Y 左 +Z 上）；tool = 末端（法兰）当前朝向
      持续收到指令 = 该臂处于点动会话；超过 cmd_timeout_s 未收到 = 会话结束、双臂保持
  /motion_ctl/whole_ctl                       std_msgs/Int32   一键姿态命令码（gamepad_pose_ctl/pose_targets.yaml）
  /gamepad/com_guard_state                    std_msgs/String  质心保护状态 OK / WARN / STOP / DISABLED（本节点发布）

与天机版（gamepad_tj_teleop）的差别
----------------------------------
  * 逆解不再调 /kinematics/inverse_kinematics 服务，改用 VR 遥操（f1_rokae_teleop）的 Placo QP，
    模型是整机 URDF，目标位姿在整机 base_link 系下表达；
  * 关节指令不经 motor_ctl，而是本进程直接向 iNex 驱动发 ServoJ 流（/inex/servo_cmd），
    上电 / 运动档 / 阻抗 / ServoJ 模式等启动时序沿用 VR 遥操控制器；
  * 质心保护用 iNex 的 /inex/com_state + VR 遥操的 WARN/STOP 逻辑，参数在 gamepad_com_guard/com_guard_config.yaml；
  * 机器人参数（URDF、关节限位、阻抗刚度、负载、规划器限幅等）读 f1_rokae_teleop 的 f1_teleop.yaml，不在这里重复。

需在 VR 遥操的 conda 环境里运行，并已 source ROS / iNex 工作区 / interface_20260623（见 start_tcp_jog.sh）。
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import yaml

_THIS_DIR = Path(__file__).parent.resolve()
_COM_GUARD_CONFIG = _THIS_DIR.parent / "gamepad_com_guard" / "com_guard_config.yaml"
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_THIS_DIR.parent / "gamepad_pose_ctl"))

import _f1_rokae_bridge as bridge  # noqa: E402


def _to_namespace(obj: Any) -> Any:
    if isinstance(obj, dict):
        return SimpleNamespace(**{k: _to_namespace(v) for k, v in obj.items()})
    return obj


def _merge(ns: SimpleNamespace, overrides: dict) -> None:
    for key, value in overrides.items():
        current = getattr(ns, key, None)
        if isinstance(value, dict) and isinstance(current, SimpleNamespace):
            _merge(current, value)
        else:
            setattr(ns, key, _to_namespace(value))


def _load_yaml(path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def parse_args(description: str) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--config", default=str(_THIS_DIR / "tcp_jog_config.yaml"))
    parser.add_argument("--com-guard-config", default=str(_COM_GUARD_CONFIG))
    parser.add_argument("--pose-config", default=None, help="pose_targets.yaml 路径")
    parser.add_argument("--f1-dir", default=None, help="f1_rokae_teleop 目录（覆盖配置与 F1_ROKAE_TELEOP_DIR）")
    return parser.parse_args()


def build_controller(args: argparse.Namespace):
    """读配置、导入 VR 遥操包并构造控制器（只加载 Placo 模型，不连真机；连真机在 run() 里）。"""
    raw = _load_yaml(args.config)
    server = raw.get("server") or {}
    f1_dir = args.f1_dir or os.environ.get("F1_ROKAE_TELEOP_DIR") or server.get("f1_rokae_teleop_dir", "~/f1_rokae_teleop")
    _, load_config = bridge.attach(f1_dir)
    from _jog_controller import JogServerSettings, RokaeTcpJogController
    from pose_executor import load_pose_settings

    cfg = load_config(server.get("f1_config") or None)
    guard = _load_yaml(args.com_guard_config)
    cfg.com_guard = _to_namespace(guard)
    cfg.teleop.scale_factor = 1.0                 # 虚拟手柄位移 1:1 作用到末端
    cfg.safety.enable = bool(server.get("collision_guard", False))
    cfg.recording.enable = False
    cfg.head.enable = False
    cfg.ros.node_name = "tcp_frame_jog_node"
    _merge(cfg, server.get("f1_overrides") or {})

    interface = raw.get("interface") or {}
    settings = JogServerSettings(
        jog_topics={side: str((interface.get(side) or {}).get("jog_topic", f"/motion_ctl/{side}_arm/tcp_jog"))
                    for side in ("left", "right")},
        jog_frame=str(server.get("jog_frame", "base")).strip().lower(),
        cmd_timeout_s=float(raw.get("cmd_timeout_s", 0.3)),
        home_on_start=bool(server.get("home_on_start", False)),
        max_speed_m_s=float(server.get("max_speed_mm_s", 150.0)) * 1e-3,
        max_speed_rad_s=float(np.deg2rad(server.get("max_speed_deg_s", 60.0))),
        max_lead_m=float(server.get("max_target_lead_mm", 20.0)) * 1e-3,
        max_lead_rad=float(np.deg2rad(server.get("max_target_lead_deg", 8.0))),
        safety_box_m=server.get("safety_box_m") or {},
        pose_topic=str(server.get("pose_topic", "/motion_ctl/whole_ctl")),
        com_state_topic=str(guard.get("state_topic", "/gamepad/com_guard_state")),
    )
    poses = load_pose_settings(args.pose_config)

    print(f"[Main] 点动配置: {args.config} | 点动坐标系: {settings.jog_frame}")
    print(f"[Main] 机器人配置: {cfg.config_path}（f1_rokae_teleop）| URDF: {cfg.robot.urdf_path}")
    print(f"[Main] 质心保护: {args.com_guard_config} enable={cfg.com_guard.enable} | 碰撞门: {cfg.safety.enable} | "
          f"已定义姿态: {sorted(poses.poses)}")
    return RokaeTcpJogController(cfg, settings, poses)


def main() -> None:
    build_controller(parse_args("珞石 F1 双臂末端点动 + 一键姿态 服务端")).run()


if __name__ == "__main__":
    main()
