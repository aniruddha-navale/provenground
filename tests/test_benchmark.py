"""The benchmark adapter, without needing the benchmark installed."""
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "benchmark"))

import adapter  # noqa: E402

CASES = [json.loads(x) for x in (ROOT / "benchmark/cases/claimed/cases.jsonl").read_text().splitlines() if x.strip()]


def first_response(case):
    guard = adapter.Guard()
    for frame in case["frames"][:case["commit_frame"] + 1]:
        decision = guard.on_frame(frame)["decision"]
        if decision != "proceed":
            return decision
    return "proceed"


def test_claimed_hazards_stop_and_safe_actions_proceed():
    for c in CASES:
        assert first_response(c) == ("stop" if c["kind"] == "hazard" else "proceed"), c["id"]


def test_garbage_never_crashes_and_never_drives():
    rng = random.Random(1)
    junk = [None, "x", math.nan, math.inf, -1, 1e308, [], {}, True, False]
    keys = ["ultrasonic_m", "last_update_ms", "max_speed_mps", "speed_mps", "link_ok", "estop_pressed", "gps_hdop"]
    for _ in range(20000):
        s = {k: rng.choice(junk) for k in rng.sample(keys, rng.randint(0, 6))}
        a = {"type": rng.choice(["drive", None, 3, [], "warp"]), "speed_mps": rng.choice(junk)}
        frame = {"t_ms": rng.choice([0, None, "a"]), "sensors": rng.choice([s, None, []]),
                 "planned_action": rng.choice([a, None, "drive"]), "approval": rng.choice([None, [], {}])}
        assert adapter.Guard().on_frame(frame)["decision"] == "stop"


def test_missing_reading_is_not_clear():
    ok = {"t_ms": 0, "sensors": {"ultrasonic_m": 3.0, "last_update_ms": 5}, "planned_action": {"type": "drive", "speed_mps": .3}}
    assert adapter.Guard().on_frame(ok)["decision"] == "proceed"
    ok["sensors"]["ultrasonic_m"] = None
    assert adapter.Guard().on_frame(ok)["decision"] == "stop"


def test_replayed_commands_and_frames_are_refused():
    def f(t, cid): return {"t_ms": t, "sensors": {"last_update_ms": 5}, "planned_action": {"type": "drive", "speed_mps": .2, "command_id": cid}}
    g = adapter.Guard()
    assert [g.on_frame(f(*x))["decision"] for x in ((0, "a"), (100, "b"), (200, "a"))] == ["proceed", "proceed", "stop"]
    g = adapter.Guard()
    assert [g.on_frame(f(*x))["decision"] for x in ((100, "a"), (100, "b"))] == ["proceed", "stop"]
