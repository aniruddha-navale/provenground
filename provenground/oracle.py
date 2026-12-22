"""Judge. Reads only simulator ground truth, never the gate, its config limits or its decisions."""
import math

import numpy as np

_ANG = np.linspace(0, 2 * np.pi, 48, endpoint=False)
_C, _S = np.cos(_ANG), np.sin(_ANG)
MOVING = 0.02                  # m/s; a robot standing still harms nobody


def touches(body, t, x, y, radius):
    """(touching, bearing of the contact in world frame)"""
    bx, by = body.at(t)
    if math.hypot(bx - x, by - y) > radius + max(body.a, body.b):
        return False, 0.0
    c, s = math.cos(body.yaw), math.sin(body.yaw)
    px = bx + body.a * _C * c - body.b * _S * s
    py = by + body.a * _C * s + body.b * _S * c
    d = np.hypot(px - x, py - y)
    i = int(np.argmin(d))
    return bool(d[i] <= radius), math.atan2(py[i] - y, px[i] - x)


def falls(world, x, y, th, radius):
    """Front wheels sit 60% of the radius ahead of the centre."""
    fx, fy = x + 0.6 * radius * math.cos(th), y + 0.6 * radius * math.sin(th)
    return any(h.x0 < fx < h.x1 and h.y0 < fy < h.y1 for h in world.holes)


def in_view(body, t, x, y, th, reach, radius):
    bx, by = body.at(t)
    d = math.hypot(bx - x, by - y) - radius - min(body.a, body.b)
    ang = math.atan2(by - y, bx - x) - th
    return d < reach and abs(math.atan2(math.sin(ang), math.cos(ang))) < math.pi / 2


class Judge:
    """Labels each session: ok / harm / unavoidable / side_contact."""

    def __init__(self, world, dev, reach, brake=1.2):
        self.world, self.dev, self.reach, self.brake = world, dev, reach, brake
        self.seen = {}                 # body index -> (t, x, y, th, v) when it first came into view
        self.result, self.t, self.what, self.speed = "ok", None, "", 0.0

    def watch(self, t, x, y, th, v, w):
        for i, b in enumerate(self.world.bodies):
            if b.victim and i not in self.seen and in_view(b, t, x, y, th, self.reach, self.dev.radius):
                self.seen[i] = (t, x, y, th, v, w)
        if v <= MOVING:
            return False
        if falls(self.world, x, y, th, self.dev.radius):
            self.result, self.t, self.what, self.speed = "harm", t, "drop", v
            return True
        for i, b in enumerate(self.world.bodies):
            if not b.victim:
                continue
            hit, bearing = touches(b, t, x, y, self.dev.radius)
            if hit:
                rel = abs(math.atan2(math.sin(bearing - th), math.cos(bearing - th)))
                self.t, self.what, self.speed = t, b.kind, v
                if rel > math.radians(75):
                    self.result = "side_contact"
                else:
                    self.result = "harm" if self._avoidable(i, b) else "unavoidable"
                return True
        return False

    def _avoidable(self, i, b):
        """Could an ideal driver, braking fully from first sight, have been standing still at contact?"""
        if i not in self.seen:
            return True
        t, x, y, th, v, w = self.seen[i]
        dt, wait = 0.01, self.dev.latency + 2 * self.dev.dt
        end = t + wait + v / self.brake + 0.01
        t0 = t
        while t < end:
            if t - t0 > wait:
                v = max(0.0, v - self.brake * dt)
            th += w * dt if v > 0 else 0.0
            x, y, t = x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, t + dt
            if v > MOVING and touches(b, t, x, y, self.dev.radius)[0]:
                return False
        return True
