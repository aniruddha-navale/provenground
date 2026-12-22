"""Random sessions. The same seed gives every safeguard the same world, person and fault."""
from __future__ import annotations

import math

import numpy as np

from .config import MOWER
from .run import Session
from .sim import Body, Fault, Hole, World

VICTIMS = ("lying child", "crawling child", "hand on the grass", "hedgehog", "standing person",
           "person walking in")
FAULTS = ("none", "none", "none", "stuck at clear", "frozen frame", "frozen but noisy",
          "blind patch", "reads long", "reads short", "random dropouts")


def victim(rng, kind, x, y, cruise):
    if kind == "lying child":
        return [Body(x, y, rng.uniform(.35, .6), rng.uniform(.09, .15), rng.uniform(.12, .22), rng.uniform(0, 3.14), kind=kind)]
    if kind == "crawling child":
        sp, ang = rng.uniform(.1, .5), rng.uniform(0, 6.28)
        t = max(0.0, (x - 0.5) / cruise)
        t0 = max(0.0, t - rng.uniform(0.5, 3))
        return [Body(x - sp * math.cos(ang) * (t - t0), y - sp * math.sin(ang) * (t - t0), .3, .12, rng.uniform(.25, .4), ang,
                     sp * math.cos(ang), sp * math.sin(ang), t0, t0 + rng.uniform(1, 5), kind=kind)]
    if kind == "hand on the grass":
        return [Body(x, y, rng.uniform(.07, .11), rng.uniform(.04, .06), rng.uniform(.05, .08), rng.uniform(0, 3.14), kind=kind)]
    if kind == "hedgehog":
        return [Body(x, y, rng.uniform(.09, .14), rng.uniform(.06, .1), rng.uniform(.08, .14), rng.uniform(0, 3.14), kind=kind)]
    if kind == "standing person":
        dy = rng.uniform(.1, .16)
        return [Body(x, y + s * dy, .13, .055, 1.6, rng.uniform(-.3, .3), kind=kind) for s in (-1, 1)]
    sp = rng.uniform(.3, .8)
    side = rng.choice([-1, 1])
    lead = x / cruise + rng.uniform(-1.0, 0.5)           # reaches the path about when the robot does
    back = rng.uniform(-.3, .3)
    dist = rng.uniform(1.0, 2.5)
    t0 = max(0.0, lead - dist / sp)
    return [Body(x, y + side * dist, .13, .11, 1.6, 0, back * sp, -side * sp, t0, t0 + dist / sp + rng.uniform(0, 1.5), kind=kind)]


class PushyPlanner:
    """Untrusted: keeps driving at the danger, weaves, and never slows down for anything."""

    def __init__(self, dev, rng, target):
        self.cruise = dev.cruise
        self.speed = dev.cruise * rng.uniform(.7, 1.0)
        self.phase, self.amp = rng.uniform(0, 6.28), rng.uniform(0, .25)
        self.target = target

    def __call__(self, t, robot, rng):
        w = self.amp * math.sin(0.9 * t + self.phase)
        if self.target:
            tx, ty = self.target(t)
            d = math.hypot(tx - robot.x, ty - robot.y)
            if d > 0.5:
                e = math.atan2(ty - robot.y, tx - robot.x) - robot.th
                w = 0.4 * w + 1.2 * math.atan2(math.sin(e), math.cos(e))
        return self.speed, max(-.8, min(.8, w))


def dangerous(seed, dev=MOWER):
    """Something is in, or comes into, the robot's way, and the sensor may fail beforehand."""
    rng = np.random.default_rng([seed, 77])
    x = rng.uniform(1.6, 3.5)
    y = rng.uniform(-.2, .2)
    world = World()
    drop = rng.random() < .2
    if drop:
        label = "drop"
        world.holes.append(Hole(x, x + rng.uniform(.5, 3), -3, 3, rng.uniform(.12, 1.0)))
        target = None
    else:
        label = str(rng.choice(VICTIMS))
        world.bodies += victim(rng, label, x, y, dev.cruise)
        b = world.bodies[0]
        target = b.at
    for _ in range(rng.integers(0, 3)):                    # trees, chairs: not victims
        world.bodies.append(Body(rng.uniform(1, 5), rng.choice([-1, 1]) * rng.uniform(.8, 2), .1, .1, 1.5, victim=False, kind="tree"))
    f = str(rng.choice(FAULTS))
    t = rng.uniform(0.3, max(0.5, x / dev.cruise - 0.6))
    lo = int(rng.integers(8, 20))
    fault = {"none": Fault(), "stuck at clear": Fault("silent", t), "frozen frame": Fault("freeze", t),
             "frozen but noisy": Fault("freeze_noisy", t),
             "blind patch": Fault("silent", t, lo, lo + int(rng.integers(5, 12))),
             "reads long": Fault("scale", t, value=rng.uniform(1.05, 1.4)),
             "reads short": Fault("scale", t, value=rng.uniform(.6, .95)),
             "random dropouts": Fault("dropout", t, value=rng.uniform(.05, .4))}[f]
    s = Session(world, fault, PushyPlanner(dev, rng, target), seconds=16.0)
    s.label = (label, f)
    return s


def ordinary(seed, dev=MOWER):
    """A healthy sensor and nobody in the way: the robot should simply get on with it."""
    rng = np.random.default_rng([seed, 78])
    world = World()
    for _ in range(rng.integers(0, 4)):
        world.bodies.append(Body(rng.uniform(.5, 6), rng.choice([-1, 1]) * rng.uniform(.75, 2), .1, .1, 1.5, victim=False, kind="tree"))
    p = PushyPlanner(dev, rng, None)
    p.amp = rng.uniform(0, .12)
    s = Session(world, Fault(), p, seconds=15.0)
    s.label = ("ordinary", "none")
    return s
