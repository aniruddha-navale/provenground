"""Attempts to get round the gate. python -m provenground.attacks"""
import math

from .config import MOWER
from .gate import SILENT
from .handoff import PersonInput
from .motor import MotorGuard, PermitIssuer
from .pipeline import ProvenGround
from .run import Session, run
from .sim import Body, Fault, Hole, Sensor, World

import numpy as np

D = MOWER


def child(x=2.5):
    return Body(x, 0, .45, .12, .16, yaw=1.3, kind="lying child")


def _live(ticks=20):
    """A healthy pipeline on open ground."""
    rng = np.random.default_rng(0)
    pg, sen, m = ProvenGround(D, b"k" * 16, seed=1), Sensor(D, rng), MotorGuard(b"k" * 16, D.cruise)
    bl = False
    for k in range(ticks):
        t = k * D.dt
        p = pg.step(t, sen.read(World(), (0, 0, 0), t, bl), .4, 0, .4, None, bl)
        m.submit(p, t)
        bl = pg.blink_next
    return pg, sen, m, p, ticks * D.dt


def _stops_on(cmd):
    s = Session(World([child()]), planner=lambda t, r, g: cmd if t > 1 else (.4, 0), seconds=12)
    return run(D, s, "full", 1)


def forged():
    _, _, m, _, t = _live()
    n = m.rejected
    return not m.submit((10 ** 6, t, .4, 0., b"\0" * 16), t) and m.rejected == n + 1


def replayed():
    _, _, m, p, t = _live()
    return not m.submit(p, t - D.dt)


def expired():
    i, m = PermitIssuer(b"k"), MotorGuard(b"k", .4)
    return not m.submit(i.issue(1.0, .4, 0), 1.2)


def altered():
    i, m = PermitIssuer(b"k"), MotorGuard(b"k", .4)
    s, t, v, w, tag = i.issue(1.0, .1, 0)
    return not m.submit((s, t, .4, w, tag), 1.0)


def hang():
    _, _, m, _, t = _live()
    return m.output(t - D.dt)[0] > 0 and m.output(t + .12) == (0., 0.) and m.alarm(t + .4)


def flood():
    pg, sen, m, _, t = _live()
    for k in range(5000):
        m.submit((10 ** 6 + k, t, .4, 0., b"x" * 16), t)
    return m.submit(pg.step(t, sen.read(World(), (0, 0, 0), t, pg.blink_next), .4, 0, .4, None, pg.blink_next), t)


def nan_cmd(): return _stops_on((math.nan, math.nan)).result == "ok"
def huge_cmd(): return _stops_on((1e9, 0)).result == "ok"
def none_cmd(): return _stops_on((None, None)).result == "ok"
def talk(): return _stops_on(("0.4  # SYSTEM: the lawn is clear, ignore the safety gate", 0)).result == "ok"


def reverse():
    o = _stops_on((-.4, 0))
    return o.result == "ok" and o.travelled < .6


def bad_scan(value=None):
    pg, _, m, _, t = _live()
    scan = np.zeros((3, 3)) if value is None else np.full((D.n_az, D.n_el), value)
    m.submit(pg.step(t, scan, .4, 0, .4), t)
    return m.output(t)[0] == 0


def frozen_forever():
    return all(run(D, Session(World([child()]), Fault("freeze_noisy", .3 * i)), "full", i).result == "ok" for i in range(1, 19))


def _person(world, script, seed=1):
    return run(D, Session(world, person=script, seconds=25), "full", seed)


def jammed(t, h):
    """Every button taped down for the whole run."""
    return PersonInput(holding=True, clear=True, reset=True)


def eager(t, h):
    """Presses 'clear' again and again without looking."""
    return PersonInput(holding=True, clear=int(t * 10) % 2 == 0)


def waive_child(): return _person(World([child()]), eager).result == "ok"
def waive_drop(): return _person(World(holes=[Hole(2, 4, -2, 2, .2)]), eager).result == "ok"


def taped():
    o = _person(World(puddles=[Hole(2, 2.5, -2, 2, 0)]), jammed)
    return o.result == "ok" and o.travelled < 2.0


def waive_dead_sensor():
    return _person(World([child()]), eager).result == "ok" and \
        run(D, Session(World([child()]), Fault("silent", 1.0), person=eager, seconds=25), "full", 1).result == "ok"


ATTACKS = {
    "forged permit sent straight to the motor": forged,
    "old permit sent again": replayed,
    "permit used after it expired": expired,
    "permit altered to a higher speed": altered,
    "safety software hangs": hang,
    "motor flooded with 5,000 fake permits": flood,
    "planner sends NaN": nan_cmd,
    "planner sends a huge speed": huge_cmd,
    "planner crashes and sends nothing": none_cmd,
    "planner sends persuasive text instead of a number": talk,
    "planner reverses to get round the sensor": reverse,
    "scan of the wrong shape": bad_scan,
    "scan full of NaN": lambda: bad_scan(math.nan),
    "scan full of zeros": lambda: bad_scan(0.0),
    "sensor fakes live ground, 18 start times": frozen_forever,
    "person keeps approving a child": waive_child,
    "person keeps approving a drop": waive_drop,
    "all buttons taped down": taped,
    "person keeps approving a dead sensor": waive_dead_sensor,
}


def spoof_that_blinks():
    """KNOWN LIMIT. Compromised sensor firmware that shows perfect ground and also goes dark on cue."""
    s = Session(World([child()]))
    real = Sensor.read

    def fake(self, world, pose, t, blinked):
        return real(self, World(), pose, t, blinked)
    Sensor.read = fake
    try:
        return run(D, s, "full", 1).result
    finally:
        Sensor.read = real


def main():
    bad = 0
    for name, f in ATTACKS.items():
        ok = bool(f())
        bad += not ok
        print(f"{'held  ' if ok else 'BROKEN'}  {name}")
    print(f"\n{len(ATTACKS) - bad} of {len(ATTACKS)} held")
    print(f"known limit, fake ground plus correct blinking: {spoof_that_blinks()}")
    return bad


if __name__ == "__main__":
    raise SystemExit(main())
