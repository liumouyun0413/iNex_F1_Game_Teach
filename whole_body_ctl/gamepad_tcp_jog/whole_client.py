"""One SDL snapshot drives all inputs; only the existing jog server writes ServoJ."""
import math
import signal
import sys
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions
from control_msgs.msg import GripperCommand
from geometry_msgs.msg import TwistStamped
from move.srv import SetControlMode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String

from gamepad_tcp_jog_publisher import GamepadTcpJogPublisher, GamepadState, cfg, resolve_device_path
from whole_input import Router
from chassis_preflight import SITE_WRITER, TOPIC

ROOT = Path(__file__).resolve().parent.parent
sys.path.extend(str(ROOT / p) for p in ('gamepad_gripper_ctl', 'gamepad_com_guard'))
import _gripper_config as grip
from com_state_gate import ComStateGate


class WholeClient(GamepadTcpJogPublisher):
    def __init__(self):
        super().__init__()
        self.router = Router()
        self.gate = ComStateGate(self)
        self.activity = {}
        for key in ('arm', 'waist'):
            self.create_subscription(String, f'/gamepad/{key}_activity',
                lambda m, k=key: self.activity.update({k: (m.data, time.monotonic())}), 1)
        self.alive = self.create_publisher(Bool, '/gamepad/input_alive', 1)
        self.waist = self.create_publisher(Bool, '/control/waist/updown', 1)
        self.pose = self.create_publisher(Int32, '/motion_ctl/whole_ctl', 1)
        self.base = self.create_publisher(TwistStamped, '/move/ManualMoveCmd', 1)
        self.manual = False
        self.mode = self.create_client(SetControlMode, '/move/SetControlMode')
        self.mode_future = None
        self.next_request = 0.
        self.trigger_ready = False
        self.base_fault = False
        # Jazzy rclpy MessageInfo has timestamps but no publisher_gid. Consume
        # our exact timestamped loopback once; any unmatched velocity trips.
        self.echoes = deque(maxlen=128)
        self.create_subscription(TwistStamped, TOPIC, self.on_base_sample, 10)
        self.inhibit_until = 0.
        self.feedback = {}
        self.grippers = {}
        self.targets = {}
        for side in ('left', 'right'):
            self.create_subscription(JointState, getattr(grip, f'GRIPPER_{side.upper()}_STATE_TOPIC'),
                lambda m, s=side: self.on_feedback(s, m), qos_profile_sensor_data)
            self.grippers[side] = self.create_publisher(GripperCommand, getattr(grip, f'GRIPPER_{side.upper()}_TOPIC'), 1)

    def on_feedback(self, side, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (len(msg.position) == 1 and 0 <= msg.position[0] <= 100 and
                -.1 <= self.get_clock().now().nanoseconds * 1e-9 - stamp < .5):
            self.feedback[side] = (msg.position[0], time.monotonic(), stamp)
        else:
            self.feedback.pop(side, None)

    @staticmethod
    def base_key(msg):
        h, v, w = msg.header, msg.twist.linear, msg.twist.angular
        return (h.stamp.sec, h.stamp.nanosec, h.frame_id, v.x,v.y,v.z,w.x,w.y,w.z)

    def on_base_sample(self, msg):
        try:
            self.echoes.remove(self.base_key(msg))
            return
        except ValueError:
            pass
        if not self.base_fault:
            self.base_fault = True
            self.get_logger().error('检测到外部底盘速度消息；退出手柄底盘控制，本次运行不再接管。')
            self.disable_base()

    def disable_base(self):
        if self.manual:
            self.send_base((0., 0., 0.))
        self.manual = self.trigger_ready = self.router.base_ready = False
        if self.mode_future is not None:
            self.mode_future.cancel()  # ignore a late reply; not a remote mode rollback
            self.mode_future = None

    def check_mode(self, now, s, available):
        if not available or self.base_fault:
            self.disable_base()
            return
        y = s.axes[4]  # SDL: up negative, down positive. LB+RY remains arm Z.
        clean = not any(s.buttons) and not any(s.hats[0]) and max(s.axes[2], s.axes[5]) <= .03
        if not (s.buttons[4] or s.buttons[5]) and y >= .8:
            self.disable_base()
            return
        engage = self.trigger_ready and clean and max(abs(s.axes[i]) for i in (0,1,3)) < .08 and y <= -.8
        self.trigger_ready = clean and max(abs(s.axes[i]) for i in (0,1,3,4)) < .08 or (self.trigger_ready and clean and -.8 < y < .8)
        if self.mode_future is not None:
            if self.mode_future.done():
                try:
                    result = self.mode_future.result()
                    self.manual = result.error_code == 0
                    if not self.manual:
                        self.get_logger().error(f'SetControlMode rejected: {result.error_msg}')
                except Exception as exc:
                    self.get_logger().error(str(exc))
                self.mode_future = None
            elif now >= self.next_request:
                self.mode_future.cancel()
                self.mode_future = None
        if engage and not self.manual and self.mode_future is None and self.mode.service_is_ready():
            infos = self.get_publishers_info_by_topic(TOPIC)
            own = [bytes(e.endpoint_gid) for e in infos if e.node_name == self.get_name() and e.node_namespace == self.get_namespace()]
            # The arm server also constructs an idle VR chassis publisher (NullXrClient).
            other = [e for e in infos if bytes(e.endpoint_gid) not in own and bytes(e.endpoint_gid) != SITE_WRITER]
            if (len(own) != 1 or not any(bytes(e.endpoint_gid) == SITE_WRITER for e in infos)
                    or len(other) > 1 or any(e.node_name != 'tcp_frame_jog_node' or e.node_namespace != '/' for e in other)):
                self.get_logger().error('发布者身份未确认，拒绝底盘使能')
                return
            self.next_request = now + 5.
            self.mode_future = self.mode.call_async(SetControlMode.Request(mode=1))

    def send_base(self, velocity):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = velocity
        self.echoes.append(self.base_key(msg))
        self.base.publish(msg)

    def _on_timer(self):
        now, wall = time.monotonic(), time.time()
        s = self._reader.get_state()
        live = (s.connected and 0 <= wall - s.ts <= .2 and len(s.axes) >= 6 and len(s.buttons) >= 6
                and bool(s.hats) and all(math.isfinite(x) and abs(x) <= 1 for x in s.axes))
        self.alive.publish(Bool(data=bool(live)))
        ready = all(k in self.activity and self.activity[k][0] == 'READY' and now-self.activity[k][1] < .5
                    for k in ('arm','waist'))
        self.check_mode(now, s, live and ready and self.gate.state == 'OK')
        clock = self.get_clock().now().nanoseconds * 1e-9
        fresh = len(self.feedback) == 2 and all(now-t < .5 and -.1 <= clock-stamp < .5 for _,t,stamp in self.feedback.values())
        intent = self.router.sample(s, wall, self.gate.state, not ready or now < self.inhibit_until, self.manual, fresh)
        if self.manual:
            self.send_base(intent.base)
        for side in self.grippers:
            self._process_arm(side, s if intent.arms else GamepadState())
        if intent.waist or intent.reset:
            self.inhibit_until = now + .5  # allow the executor's activity heartbeat to arrive
            self.router.armed = False
            if intent.waist:
                self.waist.publish(Bool(data=intent.waist > 0))
            else:
                self.pose.publish(Int32(data=1))
        for side, pub in self.grippers.items():
            if not intent.grip or not grip.GRIPPER_ENABLED:
                self.targets.pop(side, None)
                continue
            p = self.feedback[side][0]
            direction, old = self.targets.get(side, (0, p))
            old = old if direction == intent.grip else p
            step = grip.GRIPPER_JOG_RATE / max(cfg.PUB_HZ_GAMEPAD, 1.)
            target = min(100., max(0., min(p+3., max(p-3., old+intent.grip*step))))
            self.targets[side] = (intent.grip, target)
            pub.publish(GripperCommand(position=target, max_effort=grip.GRIPPER_MAX_EFFORT))


def main():
    cfg.load_tcp_jog_config()
    grip.load_gripper_config()
    cfg.JOY_DEVICE_PATH = resolve_device_path(cfg.JOY_DEVICE_PATH)
    # Keep DDS alive through shutdown so the final zero and dead input heartbeat can be sent.
    stopping = False
    def request_stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    node = WholeClient()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.disable_base()
            node.alive.publish(Bool(data=False))
        node.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()