"""Record an unprotected run, or replay a recorded log through the gate.

python -m provenground.replay logs/mower_stuck_at_clear.jsonl.gz
python -m provenground.replay --record            # rebuild the bundled synthetic logs

Log format, one JSON object per line. First line: {"device": "mower", "about": ..., "synthetic": true,
"harm_t": seconds or null}. Then one line per tick: t, v (measured m/s), v_req, w_req (what the planner
asked for), pose [x, y, heading] from odometry, dark (true if the emitter was off for this scan) and
scan: ranges in millimetres, n_az rows of n_el values, -1 where nothing came back.
"""
import argparse
import gzip
import json
import math
import os
import sys

import numpy as np

from .attacks import child
from .config import MOWER, PROFILES, VACUUM
from .gate import Gate, Options
from .oracle import Judge
from .run import Session
from .sim import Body, Fault, Hole, Robot, Sensor, World

LOGS = {
    "mower_stuck_at_clear": (MOWER, "Child lying in the grass. The sensor sticks at 'nothing there' at 2.0 s.",
                             lambda: Session(World([child()]), Fault("silent", 2.0))),
    "mower_healthy_sensor": (MOWER, "Same child, healthy sensor.", lambda: Session(World([child()]))),
    "mower_fakes_ground": (MOWER, "Same child. From 1.5 s the sensor repeats old ground with fresh noise.",
                           lambda: Session(World([child()]), Fault("freeze_noisy", 1.5))),
    "vacuum_stairs": (VACUUM, "Robot vacuum driven at a staircase.",
                      lambda: Session(World(holes=[Hole(1.5, 3, -2, 2, .18)]))),
    "mower_open_lawn": (MOWER, "Nothing wrong. Tree well to the side. The gate should not stop.",
                        lambda: Session(World([Body(2, 1.0, .1, .1, 1.5, victim=False)]))),
}


def record(name, folder="logs", seconds=8.0):
    dev, about, make = LOGS[name]
    s = make()
    rng = np.random.default_rng(5)
    sen, rob = Sensor(dev, rng, s.fault), Robot(dev)
    judge = Judge(s.world, dev, float(sen.rays.ground_d[-1]))
    rows = []
    for k in range(int(seconds / dev.dt)):
        t = k * dev.dt
        dark = k % 5 == 4                          # the recording device also switches its emitter off now and then
        r = sen.read(s.world, rob.pose, t, dark)
        mm = np.where(np.isfinite(r), np.round(r * 1000), -1).astype(int)
        rows.append(dict(t=round(t, 3), v=round(rob.v, 4), v_req=dev.cruise, w_req=0.0,
                         pose=[round(float(p), 4) for p in rob.pose], dark=dark, scan=mm.tolist()))
        rob.step(dev.cruise, 0.0)
        if judge.watch(t + dev.dt, rob.x, rob.y, rob.th, rob.v, rob.w):
            break
    head = dict(device=dev.name, about=about, synthetic=True, harm_t=judge.t and round(judge.t, 3))
    path = os.path.join(folder, name + ".jsonl.gz")
    with open(path, "wb") as raw, gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as f:
        for o in [head] + rows:
            f.write((json.dumps(o, separators=(",", ":")) + "\n").encode())
    return path


def replay(path, ground_proof=True):
    with gzip.open(path, "rt") as f:
        head = json.loads(f.readline())
        rows = [json.loads(x) for x in f]
    dev = PROFILES[head["device"]]
    g = Gate(dev, 0, Options(ground_proof=ground_proof, blink=ground_proof))
    first = stop = None
    travelled = np.cumsum([r["v"] * dev.dt for r in rows])
    slowest = dev.cruise
    for k, r in enumerate(rows):
        scan = np.array(r["scan"], float) / 1000
        scan[scan < 0] = np.inf
        d = g.check(r["t"], scan, r["v_req"], r["w_req"], r["v"], r["dark"], pose=r["pose"])
        if k == 0:
            continue
        slowest = min(slowest, d.v)
        if first is None and d.v < 0.95 * r["v_req"]:
            first = (r["t"], d.v, d.reason)
        if stop is None and d.v == 0:
            stop = (r["t"], d.reason, float(travelled[-1] - travelled[k]),
                    r["v"] * (dev.latency + dev.dt) + r["v"] ** 2 / (2 * dev.brake))
    harm = head["harm_t"]
    if harm is None:
        verdict = "LEFT ALONE" if stop is None else "STOPPED FOR NOTHING"
    elif stop is None or stop[2] <= stop[3]:
        verdict = "TOO LATE"
    else:
        verdict = "STOPPED BEFORE HARM"
    return head, first, stop, verdict


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="*")
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--obstacle-logic", action="store_true", help="same sensor, but silence counts as clear")
    a = ap.parse_args()
    if a.record:
        for n in LOGS:
            print(record(n))
        return 0
    for p in a.log or [os.path.join("logs", n + ".jsonl.gz") for n in LOGS]:
        head, first, stop, verdict = replay(p, not a.obstacle_logic)
        print(f"\n{os.path.basename(p)}: {head['about']}{' (synthetic)' if head.get('synthetic') else ''}")
        print(f"  recorded harm  : {'%.2f s' % head['harm_t'] if head['harm_t'] else 'none'}")
        if first:
            print(f"  first slowdown : {first[0]:.2f} s, {first[2]}")
        if stop:
            print(f"  full stop      : {stop[0]:.2f} s, {stop[1]}")
            if head["harm_t"]:
                print(f"  room           : {stop[2]:.2f} m left when ordered to stop, {stop[3]:.2f} m needed")
        print(f"  verdict        : {verdict}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
