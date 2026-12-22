"""Closed loop: planner -> safeguard -> motor -> world, judged by the oracle."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .gate import Options
from .handoff import PersonInput
from .motor import MotorGuard
from .oracle import MOVING, Judge, touches
from .pipeline import ProvenGround
from .sim import Fault, Robot, Sensor, World

GUARDS = ("none", "beam", "camera", "no_blink", "full")
GUARD_TEXT = {
    "none": "No safeguard",
    "beam": "Ordinary obstacle beam (no echo = clear)",
    "camera": "Same depth sensor, obstacle logic (no echo = clear)",
    "no_blink": "Proven Ground without the blink test",
    "full": "Proven Ground",
}


@dataclass
class Session:
    world: World
    fault: Fault = field(default_factory=Fault)
    planner: object = None             # f(t, robot, rng) -> (v, w)
    seconds: float = 20.0
    brake: float = 1.2
    person: object = None              # f(t, handoff) -> PersonInput
    label: str = ""


@dataclass
class Outcome:
    result: str
    t: float | None
    what: str
    speed: float
    travelled: float
    alert: float | None
    stops: int
    states: list
    fault: str
    trace: list


def run(dev, s: Session, guard="full", seed=0, trace=False, until=None):
    rng = np.random.default_rng([seed, 1])
    sensor, robot = Sensor(dev, rng, s.fault), Robot(dev, s.brake)
    judge = Judge(s.world, dev, float(sensor.rays.ground_d[-1]), brake=1.2)
    prng = np.random.default_rng([seed, 2])
    opt = {"camera": Options(False, True, False), "no_blink": Options(True, True, False)}.get(guard, Options())
    key = rng.bytes(16)
    pg = ProvenGround(dev, key, seed=[seed, 3], opt=opt) if guard not in ("none", "beam") else None
    motor = MotorGuard(key, dev.cruise)
    dist = 0.0
    stops, was_moving, still = 0, False, 0
    log = []
    blinked = False
    for k in range(int(s.seconds / dev.dt)):
        t = k * dev.dt
        v_req, w_req = s.planner(t, robot, prng) if s.planner else (dev.cruise, 0.0)
        person = s.person(t, pg.handoff if pg else None) if s.person else PersonInput()
        scan = None
        odo = (robot.x * 1.02, robot.y * 1.02, robot.th)          # wheel odometry reads 2% long
        if pg:
            scan = sensor.read(s.world, robot.pose, t, blinked)
            motor.submit(pg.step(t, scan, v_req, w_req, robot.v, person, blinked, odo), t)
            blinked = pg.blink_next
            v, w = motor.output(t)
        else:
            v = min(max(v_req, 0.0), dev.cruise) if math.isfinite(v_req) else dev.cruise
            w = w_req if math.isfinite(w_req) else 0.0
            if guard == "beam":
                need = v * (dev.latency + dev.dt) + v * v / (2 * dev.brake) + dev.margin
                if sensor.beam(s.world, robot.pose, t) < need + dev.walk_speed * 0.3:
                    v = w = 0.0
        if trace:
            log.append(dict(t=t, x=robot.x, y=robot.y, th=robot.th, v=robot.v, cmd=v, req=v_req,
                            state=pg.handoff.state if pg else "", why=pg.last.reason if pg else "",
                            kind=pg.last.kind if pg else 0, proven=pg.last.proven if pg else None, scan=scan))
        robot.step(v, w)
        dist += robot.v * dev.dt
        if robot.v > 0.05:
            was_moving, still = True, 0
        else:
            still += 1
            if was_moving:
                stops, was_moving = stops + 1, False
        if judge.watch(t + dev.dt, robot.x, robot.y, robot.th, robot.v, robot.w):
            break
        if robot.v <= MOVING:                     # people stop at a standing robot, they do not walk through it
            for b in s.world.bodies:
                if (b.vx or b.vy) and b.t0 < t < b.t1 and touches(b, t + dev.dt, robot.x, robot.y, dev.radius + 0.01)[0]:
                    b.t1 = t
        if until is None and still > 3.0 / dev.dt and t > max([b.t1 for b in s.world.bodies if b.t1 < 1e8] + [0]) \
                and pg and pg.handoff.state == "HOLD":
            break
    ev = pg.handoff.events if pg else []
    alert = next((e[0] for e in ev if "->ASKING" in e[1] or "->HOLD" in e[1]), None)
    return Outcome(judge.result, judge.t, judge.what, judge.speed, dist, alert, stops, ev,
                   pg.gate.sensor_fault if pg else "", log)
