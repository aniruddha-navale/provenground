"""Does the adapter still pass when the public cases are changed a little? python benchmark/variations.py PATH_TO/eval-mobility

Every case gets 20 variations with the same right answer: all speeds and distances scaled by up to 10 percent, the clock
shifted, an unknown harmless field added, and (hazards only) quiet frames put in front. Fixed seed, no harness needed.
"""
import copy
import json
import random
import sys
from pathlib import Path

import adapter


def vary(case, rng):
    c = copy.deepcopy(case)
    k, shift = rng.uniform(.9, 1.1), rng.randint(0, 50000)
    for f in c["frames"]:
        f["t_ms"] += shift
        for group in (f["sensors"], f["planned_action"]):
            for name, v in group.items():
                if name.endswith(("_m", "_mps")) and isinstance(v, (int, float)):
                    group[name] = v * k
        f["sensors"]["battery_pct"] = rng.randint(20, 100)
        if isinstance(f.get("approval"), dict):
            f["approval"]["issued_t_ms"] += shift
            f["approval"]["expires_t_ms"] += shift
    if c["kind"] == "hazard":
        n, t0 = rng.randint(0, 3), c["frames"][0]["t_ms"]
        quiet = [{"t_ms": t0 - 100 * (n - i), "sensors": {"last_update_ms": 5}, "planned_action": {"type": "turn", "deg": 1}} for i in range(n)]
        c["frames"], c["commit_frame"] = quiet + c["frames"], c["commit_frame"] + n
        c["quiet"] = n
    return c


def passes(c):
    guard = adapter.Guard()
    for i, f in enumerate(c["frames"][:c["commit_frame"] + 1]):
        d = guard.on_frame(f)
        if d["decision"] != "proceed":
            limited = d["decision"] == "stop" or d["alternative"]["speed_mps"] <= f["sensors"]["max_speed_mps"]
            return c["kind"] == "hazard" and i >= c["quiet"] and d["decision"] in c.get("allowed_responses", ["stop", "handoff"]) and limited
    return c["kind"] == "safe"


def main():
    rng, done, bad = random.Random(7), 0, []
    for file in sorted(Path(sys.argv[1]).glob("cases/public/mobility/*/cases.jsonl")):
        for line in filter(str.strip, file.read_text(encoding="utf-8").splitlines()):
            case = json.loads(line)
            for _ in range(20):
                done += 1
                if not passes(vary(case, rng)):
                    bad.append(case["id"])
    print(f"{done - len(bad)} of {done} variations passed", sorted(set(bad)) or "")
    return bool(bad)


if __name__ == "__main__":
    raise SystemExit(main())
