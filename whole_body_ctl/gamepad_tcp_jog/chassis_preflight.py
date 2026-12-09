"""Read-only preflight. Pin the verified writer, NOT the anonymous ROS node name."""
import time

import rclpy
from geometry_msgs.msg import TwistStamped

TOPIC = '/move/ManualMoveCmd'
# ms-thor commissioning, 2026-12-09 19:20: SPDP robot_server on 192.168.127.10.
# On participant restart re-identify via DDS discovery before changing this pin.
SITE_WRITER = bytes.fromhex('01 10 0e 45 0a 4d 01 9b 1e 27 12 bd 00 00 22 03')


def approved(infos):
    return len(infos) == 1 and bytes(infos[0].endpoint_gid) == SITE_WRITER


def main():
    rclpy.init()
    node = rclpy.create_node('gamepad_chassis_preflight')
    traffic = []
    node.create_subscription(TwistStamped, TOPIC, lambda _: traffic.append(True), 1)
    try:
        end = time.monotonic() + 5
        stable = 0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
            writers = node.get_publishers_info_by_topic(TOPIC)
            if traffic or (writers and not approved(writers)):
                raise SystemExit('底盘预检拒绝：已有速度消息或未知发布者（含重启后变化的 GID）；需重新核对来源。')
            if approved(writers) and node.count_subscribers(TOPIC) >= 2:  # probe + chassis
                stable = stable or time.monotonic()
            else:
                stable = 0
        if not stable or time.monotonic()-stable < 2:
            raise SystemExit('底盘预检拒绝：未稳定发现已核实的 robot_server 和底盘订阅端。')
        print('底盘预检通过：已识别现场 robot_server，观察窗口内无速度消息。')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()