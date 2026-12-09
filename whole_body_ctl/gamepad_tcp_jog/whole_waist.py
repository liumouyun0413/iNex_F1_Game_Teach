"""Wrap the site's EC executor; preserve its IK, body partition and ini file."""
import os
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(os.environ['F1_ROKAE_TELEOP_DIR']) / 'EC_Line_Control'))
import waist_updown_ros2 as ec
from std_msgs.msg import Bool, String


class GuardedWaist(ec.WaistUpDownController):
    def __init__(self):
        super().__init__()
        self.pad_at = self.guard_at = self.joints_at = 0.
        self.guard = 'UNKNOWN'
        self.up = True
        self.status = self.create_publisher(String, '/gamepad/waist_activity', 1)
        self.create_subscription(Bool, '/gamepad/input_alive', self.pad, 1)
        self.create_subscription(String, '/gamepad/com_guard_state', self.com, 1)
        self.create_timer(.05, self.tick)

    def joint_state_callback(self, msg):
        present = {ec._BODY_NAME_ALIASES.get(n, n) for n, q in zip(msg.name, msg.position) if math.isfinite(q)}
        if not set(ec.ALL_BODY_JOINT_NAMES).issubset(present):
            self.joints_at = 0.
            return
        super().joint_state_callback(msg)
        self.joints_at = time.monotonic()

    def pad(self, msg):
        self.pad_at = time.monotonic() if msg.data else 0.

    def com(self, msg):
        self.guard, self.guard_at = msg.data, time.monotonic()

    def allowed(self, up):
        now = time.monotonic()
        return (now - self.pad_at < .3 and now - self.guard_at < .5 and now - self.joints_at < .5
                and (self.guard == 'OK' or (not up and self.guard == 'WARN')))

    def updown_callback(self, msg):
        if self.is_moving or not self.allowed(msg.data):
            return
        self.up = msg.data
        super().updown_callback(msg)
        self.tick()

    def tick(self):
        if self.is_moving and not self.allowed(self.up):
            self._stream_stop.set()  # EC worker cancels its own MoveTo goal
        state = 'MOVING' if self.is_moving else ('READY' if self._ready else 'INIT')
        self.status.publish(String(data=state))


if __name__ == '__main__':
    # Use the original setup, executor, idle-power watchdog and SIGTERM teardown.
    ec.WaistUpDownController = GuardedWaist
    ec.main()