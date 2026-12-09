"""Pure input arbitration. An inhibited or disconnected input is never queued."""
import math
from dataclasses import dataclass


@dataclass
class Intent:
    arms: bool = False
    waist: int = 0
    reset: bool = False
    grip: int = 0
    base: tuple = (0., 0., 0.)


class Router:
    def __init__(self):
        self.armed = False
        self.prev_hat = self.prev_a = False
        self.base_ready = False
        self.triggers = [False, False]

    def sample(self, s, wall, com, busy, manual, feedback):
        out = Intent()
        if (not s.connected or not 0 <= wall - s.ts <= .2 or len(s.axes) < 6
                or len(s.buttons) < 6 or not s.hats or not all(
                    math.isfinite(x) and abs(x) <= 1 for x in s.axes)):
            self.__init__()
            return out
        x, y, lt, yaw, z, rt = s.axes[:6]
        dx, dy = s.hats[0]
        a, lb, rb = (bool(s.buttons[i]) for i in (0, 4, 5))
        sticks_idle = max(map(abs, (x, y, yaw, z))) < .08
        neutral = sticks_idle and not any(s.buttons) and not (dx or dy) and max(lt, rt) <= .03
        hat_edge, a_edge = not self.prev_hat, not self.prev_a
        self.prev_hat, self.prev_a = bool(dx or dy), a
        for i, v in enumerate((lt, rt)):
            self.triggers[i] = v > (.03 if self.triggers[i] else .08)
        if busy or com not in ('OK', 'WARN', 'STOP'):
            self.armed = self.base_ready = False
            return out
        if not self.armed:
            self.armed = neutral
            self.base_ready = neutral and manual and com == 'OK'
            return out
        if not feedback and any(self.triggers):
            self.armed = self.base_ready = False
            return out
        if not (lb or rb or a or dx or dy or any(self.triggers)) and com == 'OK' and manual:
            if sticks_idle:
                self.base_ready = True
            if self.base_ready:
                out.base = tuple(v*k if abs(v) >= .08 else 0. for v,k in ((y,-.3),(x,-.3),(yaw,-.5)))
        else:
            self.base_ready = False
        if lb or rb:
            out.arms = lb and not a and com != 'STOP'
        elif sticks_idle and a and not (dx or dy or any(self.triggers)):
            out.reset = a_edge
        elif sticks_idle and not a and not any(self.triggers) and not dx and dy in (-1, 1):
            if hat_edge and (com == 'OK' or (com == 'WARN' and dy < 0)):
                out.waist = dy
        elif sticks_idle and not (a or dx or dy) and com != 'STOP':
            close, opening = self.triggers
            out.grip = int(opening) - int(close)
        return out