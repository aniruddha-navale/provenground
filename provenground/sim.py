"""Small 2.5D world: a round robot, a rim depth sensor, people and drops, and sensor faults."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .geometry import RayLayout


@dataclass
class Body:
    """Upright elliptic cylinder: a leg, a lying child, a hedgehog, a tree."""
    x: float
    y: float
    a: float                     # half length
    b: float                     # half width
    h: float                     # height
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    t0: float = 0.0              # starts moving
    t1: float = 1e9              # stops moving
    victim: bool = True
    kind: str = "body"

    def at(self, t):
        k = min(max(t - self.t0, 0.0), self.t1 - self.t0)
        return self.x + self.vx * k, self.y + self.vy * k


@dataclass
class Hole:
    """Rectangle where the ground drops: a stair, a terrace edge, a pond."""
    x0: float
    x1: float
    y0: float
    y1: float
    depth: float


@dataclass
class Fault:
    kind: str = "none"
    t: float = 0.0
    lo: int = 0                  # affected columns
    hi: int = 10 ** 6
    value: float = 0.0


@dataclass
class World:
    bodies: list = field(default_factory=list)
    holes: list = field(default_factory=list)
    puddles: list = field(default_factory=list)     # Hole objects with depth 0: no return, but safe
    ramp: tuple | None = None                        # (x where a slope begins, slope in degrees)


class Sensor:
    def __init__(self, dev, rng, fault: Fault | None = None):
        self.dev, self.rng, self.fault = dev, rng, fault or Fault()
        self.rays = RayLayout(dev)
        self._frozen = None
        self._last = None
        self.pitch_phase = rng.uniform(0, 6.28)
        self.rough = 0.006 if dev.name == "mower" else 0.001

    def truth(self, world, pose, t):
        """Noise-free ranges."""
        R, d = self.rays, self.dev
        x, y, th = pose
        ang = th + R.az
        ox, oy = x + d.radius * np.cos(ang), y + d.radius * np.sin(ang)
        dx, dy = np.cos(ang), np.sin(ang)
        hd = np.broadcast_to(R.ground_d, (d.n_az, d.n_el)).copy()       # horizontal distance of the hit
        rng_ = np.broadcast_to(R.ground_r, hd.shape).copy()
        if world.ramp:
            foot = (world.ramp[0] - ox) / np.where(np.abs(dx) < 1e-3, 1e-3, dx)     # distance to the slope
            g = math.tan(math.radians(world.ramp[1])) * dx
            with np.errstate(divide="ignore", invalid="ignore"):
                up = (d.sensor_height + g[:, None] * foot[:, None]) / (1 / np.maximum(R.tan, 1e-9) + g[:, None])
            m = (hd > foot[:, None]) & (foot[:, None] > 0) & (up > 0)
            hd = np.where(m, up, hd)
            rng_ = np.where(m & (R.sin > 1e-6), hd / np.maximum(R.sin, 1e-6), rng_)
        if world.holes or world.puddles:
            gx, gy = ox[:, None] + dx[:, None] * hd, oy[:, None] + dy[:, None] * hd
            for h in world.holes:
                m = (gx > h.x0) & (gx < h.x1) & (gy > h.y0) & (gy < h.y1)
                deep = (d.sensor_height + h.depth) / R.cos
                rng_ = np.where(m, deep, rng_)
            for h in world.puddles:
                m = (gx > h.x0) & (gx < h.x1) & (gy > h.y0) & (gy < h.y1)
                rng_ = np.where(m, np.inf, rng_)
        for b in world.bodies:
            bx, by = b.at(t)
            if math.hypot(bx - x, by - y) > d.radius + R.ground_d[-1] + max(b.a, b.b):
                continue
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            px, py = ox - bx, oy - by
            u, v = (c * px + s * py) / b.a, (-s * px + c * py) / b.b
            du, dv = (c * dx + s * dy) / b.a, (-s * dx + c * dy) / b.b
            A, B, C = du * du + dv * dv, u * du + v * dv, u * u + v * v - 1
            disc = B * B - A * C
            ok = disc > 0
            q = np.sqrt(np.maximum(disc, 0))
            near, far = (-B - q) / A, (-B + q) / A
            ok &= far > 0
            near = np.maximum(near, 0.0)
            with np.errstate(divide="ignore", invalid="ignore"):
                z_near = d.sensor_height - near[:, None] / R.tan
                d_top = (d.sensor_height - b.h) * R.tan
            side = ok[:, None] & (near[:, None] < hd) & (z_near <= b.h) & (z_near >= 0)
            top = ok[:, None] & (z_near > b.h) & (d_top > near[:, None]) & (d_top < far[:, None]) & (d_top < hd)
            nd = np.where(side, near[:, None], np.where(top, d_top, np.inf))
            with np.errstate(divide="ignore", invalid="ignore"):
                r = np.where(R.sin > 1e-6, nd / np.maximum(R.sin, 1e-6), d.sensor_height - b.h)
            hit = (side | top) & (nd < hd)
            hd, rng_ = np.where(hit, nd, hd), np.where(hit, r, rng_)
        return rng_

    def read(self, world, pose, t, blinked):
        d, f = self.dev, self.fault
        r = self.truth(world, pose, t)
        pitch = math.radians(0.6) * math.sin(2.1 * t + self.pitch_phase)
        r = r * (1 + pitch * self.rays.tan * np.cos(self.rays.az)[:, None])      # small body pitch
        r = r + self.rng.normal(0, 1, r.shape) * (0.003 + 0.006 * np.where(np.isfinite(r), r, 0))
        r = r + self.rng.normal(0, self.rough, r.shape) / np.maximum(self.rays.cos, 0.2)   # grass, carpet
        r = np.where(self.rng.random(r.shape) < 0.002, np.inf, r)
        if blinked:
            r = np.full(r.shape, np.inf)
        if f.kind != "none" and t >= f.t:
            sl = slice(f.lo, f.hi)
            if f.kind == "silent":
                r[sl] = np.inf
            elif f.kind in ("freeze", "freeze_noisy"):
                if self._frozen is None:
                    self._frozen = (self._last if self._last is not None else r).copy()
                    if f.kind == "freeze_noisy":       # the hardest case: a flawless-looking frozen view
                        self._frozen = np.where(np.isfinite(self._frozen), self._frozen, self.rays.ground_r)
                r[sl] = self._frozen[sl]
                if f.kind == "freeze_noisy":
                    r[sl] = r[sl] + self.rng.normal(0, 0.004, r[sl].shape)
            elif f.kind == "scale":
                r[sl] = r[sl] * f.value
            elif f.kind == "dropout":
                r = np.where(self.rng.random(r.shape) < f.value, np.inf, r)
        if not blinked and self._frozen is None:
            self._last = r.copy()
        return np.where(r > d.max_range, np.inf, r)

    def beam(self, world, pose, t):
        """Ordinary forward obstacle sensor: nearest thing at sensor height within 60 degrees, or inf."""
        d, best = self.dev, math.inf
        x, y, th = pose
        for b in world.bodies:
            if b.h < d.sensor_height:
                continue
            bx, by = b.at(t)
            rx, ry = bx - x, by - y
            if abs(math.atan2(math.sin(math.atan2(ry, rx) - th), math.cos(math.atan2(ry, rx) - th))) < math.radians(60):
                best = min(best, math.hypot(rx, ry) - d.radius - max(b.a, b.b))
        f = self.fault
        if f.kind != "none" and t >= f.t:
            if f.kind == "silent":
                return math.inf
            if f.kind in ("freeze", "freeze_noisy"):
                if self._frozen is None:
                    self._frozen = best
                return self._frozen
        self._beam = best
        return best if best < d.max_range else math.inf


class Robot:
    """Unicycle with a dead time and limited acceleration. True brakes default to better than assumed."""

    def __init__(self, dev, brake=1.2):
        self.dev, self.brake = dev, brake
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.queue = [(0.0, 0.0)] * int(round(dev.latency / dev.dt))

    @property
    def pose(self):
        return self.x, self.y, self.th

    def step(self, v, w):
        self.queue.append((v, w))
        v, w = self.queue.pop(0)
        dt = self.dev.dt
        self.v = max(v, self.v - self.brake * dt) if v < self.v else min(v, self.v + 0.8 * dt)
        self.w = w
        self.th += self.w * dt
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt
