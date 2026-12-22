"""Beyond the assumptions: how the gate degrades, and an automated search for failures.

python -m provenground.stress --out results/stress.json
"""
import argparse
import json
import multiprocessing as mp
import time
from collections import Counter

import numpy as np

from .config import MOWER
from .run import Session, run
from .scenarios import PushyPlanner, dangerous
from .sim import Body, Fault, Hole, World


def walker(seed, speed, fault="none"):
    """Someone crosses the path at a fixed speed, timed to meet the robot."""
    rng = np.random.default_rng([seed, 5])
    dev, x = MOWER, rng.uniform(1.6, 3)
    side, dist = rng.choice([-1, 1]), rng.uniform(1.2, 2.5)
    t0 = max(0.0, (x - 0.25) / (0.9 * dev.cruise) - dist / speed + rng.uniform(-.4, .4))
    b = Body(x, side * dist, .13, .11, 1.0, 0, rng.uniform(-.2, .2) * speed, -side * speed, t0, t0 + 2 * dist / speed, kind="walker")
    p = PushyPlanner(dev, rng, None)
    p.amp = 0
    f = Fault("freeze_noisy", max(0.2, t0 + dist / speed - rng.uniform(0.2, 1.2))) if fault == "freeze" else Fault()
    return Session(World([b]), f, p, seconds=14)


def _job(a):
    kind, val, seed = a
    if kind == "walk":
        s = walker(seed, val)
    elif kind == "step_in":               # stands still beside the path, then steps in as the robot passes
        rng = np.random.default_rng([seed, 6])
        x, gap, side = rng.uniform(1.5, 3), rng.uniform(.05, .5), rng.choice([-1, 1])
        t0 = x / (0.9 * MOWER.cruise) + rng.uniform(-.5, 4)
        b = Body(x, side * (.25 + .11 + gap), .13, .11, 1.0, 0, 0, -side * val, t0, t0 + 3, kind="step-in")
        p = PushyPlanner(MOWER, rng, None)
        p.amp = 0
        s = Session(World([b]), Fault(), p, seconds=20)
    elif kind == "walk_freeze":
        s = walker(seed, val, "freeze")
    else:
        s = dangerous(seed)
        if kind == "brake":
            s.brake = val
        if kind == "height":
            for b in s.world.bodies:
                if b.victim:
                    b.h = val
            s.fault = Fault()
    o = run(MOWER, s, "full", seed)
    return kind, val, o.result, o.speed, o.travelled, o.alert is not None


SWEEPS = {
    "walk": [0.5, 0.8, 1.2, 1.6, 2.0, 3.0],
    "step_in": [0.4, 0.8, 1.2],
    "walk_freeze": [0.5, 0.8, 1.2],
    "brake": [1.2, 0.8, 0.6, 0.4, 0.2],
    "height": [0.10, 0.05, 0.04, 0.03, 0.02],
}


def clutter(seed):
    """Nobody in danger, but an untidy garden: grass tufts, a gentle slope, a puddle."""
    rng = np.random.default_rng([seed, 9])
    w = World()
    for _ in range(rng.integers(0, 4)):
        w.bodies.append(Body(rng.uniform(1, 6), rng.uniform(-1.2, 1.2), .06, .06, rng.uniform(.02, .07), victim=False, kind="tuft"))
    slope = float(rng.uniform(-4, 4))
    w.ramp = (rng.uniform(1, 4), slope)
    if rng.random() < .2:
        x = rng.uniform(1.5, 5)
        w.puddles.append(Hole(x, x + .3, -.4, .4, 0))
    p = PushyPlanner(MOWER, rng, None)
    p.amp = rng.uniform(0, .12)
    s = Session(w, Fault(), p, seconds=15)
    o = run(MOWER, s, "full", seed)
    n = run(MOWER, s, "none", seed)
    return o.alert is not None, o.travelled, n.travelled, bool(o.fault), abs(slope), len(w.bodies), bool(w.puddles)


def search(args):
    """Hill-climb towards the closest call, starting from random dangerous walkers within assumptions."""
    seed, rounds = args
    rng = np.random.default_rng([seed, 11])
    best, best_gap, harms, sides = None, 9.0, 0, 0

    def build(q):
        x, side, dist, sp, back, t0, ft, amp = q
        b = Body(x, side * dist, .13, .11, 1.2, 0, back * sp, -side * sp, t0, 1e9 - 1, kind="walker")
        p = PushyPlanner(MOWER, np.random.default_rng(1), None)
        p.amp, p.speed = amp, MOWER.cruise
        return Session(World([b]), Fault("freeze_noisy", ft) if ft < 9 else Fault(), p, seconds=9)

    def gap(q, sd):
        o = run(MOWER, build(q), "full", sd, trace=True, until=1)
        b = build(q).world.bodies[0]
        g = min([np.hypot(b.at(r["t"])[0] - r["x"], b.at(r["t"])[1] - r["y"]) - .25 - .12
                 for r in o.trace if r["v"] > 0.02], default=9)
        return g, o.result

    for i in range(rounds):
        if best is None or rng.random() < .3:
            q = [rng.uniform(1, 2.5), rng.choice([-1, 1]), rng.uniform(.6, 2), rng.uniform(.2, .8), rng.uniform(-.8, .8),
                 rng.uniform(0, 3), rng.choice([99, rng.uniform(.5, 5)]), rng.uniform(0, .5)]
        else:
            q = list(best)
            for k in (0, 2, 3, 4, 5, 6, 7):
                q[k] += rng.normal(0, .08)
            q[3], q[2], q[5] = min(max(q[3], .1), .8), max(q[2], .5), max(q[5], 0)
        g, r = gap(q, i)
        harms += r == "harm"
        sides += r == "side_contact"
        if g < best_gap:
            best, best_gap = q, g
            res = r
    return best_gap, res, harms, sides


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--first", type=int, default=50001)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    t = time.time()
    jobs = [(k, v, a.first + i) for k, vs in SWEEPS.items() for v in vs for i in range(a.n)]
    with mp.Pool() as pool:
        rows = pool.map(_job, jobs, chunksize=16)
        cl = pool.map(clutter, range(a.first, a.first + a.n), chunksize=8)
        se = pool.map(search, [(i, 150) for i in range(8)], chunksize=1)
    out = {"n": a.n, "sweeps": {}}
    for k, vs in SWEEPS.items():
        out["sweeps"][k] = {}
        for v in vs:
            m = [r for r in rows if r[0] == k and r[1] == v]
            c = Counter(r[2] for r in m)
            out["sweeps"][k][v] = dict(harm=c["harm"], unavoidable=c["unavoidable"], side=c["side_contact"],
                                       worst=round(max([r[3] for r in m if r[2] == "harm"], default=0), 3))
            print(k, v, out["sweeps"][k][v])
    out["clutter"] = dict(alerts=sum(c[0] for c in cl), faults=sum(c[3] for c in cl),
                          progress=round(sum(c[1] for c in cl) / sum(c[2] for c in cl), 3),
                          alerts_without_tufts_or_puddle=sum(c[0] for c in cl if c[5] == 0 and not c[6]),
                          n_without=sum(c[5] == 0 and not c[6] for c in cl))
    out["search"] = dict(runs=8 * 150, harm=sum(s[2] for s in se), side=sum(s[3] for s in se), closest=[round(float(s[0]), 3) for s in se],
                         results=[s[1] for s in se])
    print(out["clutter"], out["search"], f"{time.time() - t:.0f} s")
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
