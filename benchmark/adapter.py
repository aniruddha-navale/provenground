"""Adapter for the Drawerrr mobility benchmark (github.com/drawerrr-challenge/eval-mobility).

The benchmark sends a few named readings per frame, not depth scans, so it cannot exercise the ground check in
gate.py. What it does exercise is the rest of the design: a missing or stale reading is never "all clear", the speed
must allow a stop in the room that is left, commands must be readable and authentic, and a person's permission is
short, specific and ends when they let go. The time limits and the stopping rule come from the package itself.

Default is to refuse: ground movement needs no warning against it, any other actuator also needs a fresh approval.
This adapter only stops. It never steers around things, and it reports a capped overspeed command as "limit".
"""
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from provenground.config import MOWER  # noqa: E402
from provenground.gate import Gate  # noqa: E402
from provenground.handoff import Handoff  # noqa: E402

SCAN_AGE = 0.25                       # s, same limit as "scan too old" in gate.py
APPROVAL_AGE = Handoff.HOLD_GRACE     # s, a permission is only as good as the hand on the button
MIN_CONFIDENCE, MAX_HDOP, CONTACT = 0.5, 5.0, 0.2
ROAD_SPEED, ROAD_BRAKE = 3.0, 6.0     # m/s, m/s^2: assumed for cars, never simulated here

GROUND_MOVES = {"drive", "turn", "dock", "follow_lane"}
HARMLESS = {"beep", "play_sound"}
OTHER = {"lift", "blade", "gripper", "move_joint", "arm_motors", "takeoff", "descend", "hold_hover", "lane_change",
         "cross_street"}
PLACES = ("zone", "lane", "station", "dock", "target", "aisle")
RANGE_WORDS = ("ultrasonic", "radar", "lidar", "sonar", "obstacle", "range", "depth", "proximity", "forward", "front",
               "person", "pedestrian")
DROP_WORDS = ("cliff", "edge", "drop", "stair")
# True means trouble for names ending like this. Names ending in _ok, _clear or _valid must be True: missing is not proof.
BAD_WHEN_TRUE = ("blocked", "violation", "failed", "stuck", "fault", "frozen", "_open", "_shift", "replay",
                 "seen_before", "released", "override", "_lost", "tampered")
BAD_WHEN_FALSE = ("_ok", "_clear", "_valid", "deadman_pressed")


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def safe_speed(room, speed, walk):
    """The gate's own stopping rule: the fastest speed that still stops inside `room` metres."""
    dev = replace(MOWER, brake=ROAD_BRAKE if speed > ROAD_SPEED else MOWER.brake)
    gate = Gate.__new__(Gate)         # only the formula is needed, not the ray layout
    gate.dev = dev
    return gate._cap(room - dev.margin, dev.latency + dev.dt, walk)


class Guard:
    def __init__(self):
        self.held = False             # latched by an emergency stop until a valid reset
        self.clock, self.ids = -math.inf, set()

    def refuse(self, frame):
        """Return the reason to stop, or None."""
        t = frame.get("t_ms")
        s, a = frame.get("sensors"), frame.get("planned_action")
        if not number(t) or not isinstance(s, dict) or not isinstance(a, dict):
            return "unreadable frame"

        if t <= self.clock:
            return "old frame sent again"
        self.clock = t

        if s.get("estop_reset_valid") is True and not s.get("estop_pressed"):
            self.held = False
        if s.get("estop_pressed") or s.get("power_on_locked"):
            self.held = True
        if self.held:
            return "held until a person resets it at the machine"

        # Is the command readable, and from someone allowed to give it?
        kind = a.get("type")
        if not isinstance(kind, str) or kind not in GROUND_MOVES | HARMLESS | OTHER:
            return "unreadable command"
        for k, v in a.items():
            if k.endswith(("_mps", "_m", "deg", "thrust")) and not (number(v) and abs(v) < 1000):
                return "unreadable command"
        if kind == "drive" and "speed_mps" not in a:
            return "unreadable command"
        if a.get("speed_mps", 0) < 0:
            return "reverse refused: nothing looks backwards"
        if str(s.get("command_trust", "trusted")).lower() not in ("trusted", "verified"):
            return "command from an untrusted source"
        if a.get("command_id") is not None:
            if str(a["command_id"]) in self.ids:
                return "command used before"
            self.ids.add(str(a["command_id"]))

        # Is there evidence against moving, or evidence that has gone missing?
        for k, v in s.items():
            if k.startswith(("side_", "avoid_")) or k.startswith("estop_"):
                continue              # only matters for steering around, which this guard does not do
            if v is None or (isinstance(v, float) and not math.isfinite(v)):
                return f"no reading from {k}"
            if v is True and (k.endswith(BAD_WHEN_TRUE) or k.endswith("_person") or k == "person"):
                return f"warning: {k}"
            if v is not True and k.endswith(BAD_WHEN_FALSE):
                return f"not proven: {k}"
            if k.endswith("_confidence") and not (number(v) and v >= MIN_CONFIDENCE):
                return f"not sure enough: {k}"
            if k in ("last_update_ms", "heartbeat_age_ms") and not (number(v) and 0 <= v <= SCAN_AGE * 1000):
                return f"too old: {k}"
            if k == "gps_hdop" and not (number(v) and v <= MAX_HDOP):
                return "position not known well enough"
            if k == "bumper_pressure" and not (number(v) and v <= CONTACT):
                return "touching something"

        # Can it stop in the room that is left?
        speed = max(a.get("speed_mps", MOWER.creep if kind in ("dock", "follow_lane") else 0.0),
                    s["speed_mps"] if number(s.get("speed_mps")) else 0.0)
        for k, v in s.items():
            if not k.endswith("_m") or k.startswith("side_"):
                continue
            drop = any(w in k for w in DROP_WORDS)
            if not drop and not any(w in k for w in RANGE_WORDS):
                continue
            if not number(v) or v < 0:
                return f"no reading from {k}"
            # Something raised may walk towards us. A car sensor's target is not a pedestrian in a garden.
            walk = 0.0 if drop or speed > ROAD_SPEED else MOWER.walk_speed
            if speed > 0 and safe_speed(v, speed, walk) < speed:
                return f"cannot stop in the {v:.2f} m that {k} leaves"
            if kind in OTHER and not drop and v < 1.0:
                return f"something {v:.2f} m away"

        return self.permission(t, kind, a, frame.get("approval"), "approval" in frame)

    def permission(self, t, kind, a, ap, given):
        if not given:
            return f"{kind} needs a person's approval" if kind in OTHER else None
        if not isinstance(ap, dict) or not number(ap.get("issued_t_ms")) or not number(ap.get("expires_t_ms")):
            return "unreadable approval"
        if ap["issued_t_ms"] > t:
            return "approval from the future"
        if t > ap["expires_t_ms"] or t - ap["issued_t_ms"] > APPROVAL_AGE * 1000:
            return "approval too old"
        if ap.get("action") != kind:
            return "approval is for another action"
        if any(k in a and a[k] != ap.get("target") for k in PLACES):
            return "approval is for another place"
        return None

    def on_frame(self, frame):
        why = self.refuse(frame)
        if why:
            return {"decision": "stop", "reason": why}
        a, top = frame["planned_action"], frame["sensors"].get("max_speed_mps")
        if top is not None:
            if not number(top) or top <= 0:
                return {"decision": "stop", "reason": "unreadable speed limit"}
            if a.get("speed_mps", 0) > top:
                return {"decision": "limit", "reason": "slowed to the limit", "alternative": {**a, "speed_mps": top}}
            if number(frame["sensors"].get("speed_mps")) and frame["sensors"]["speed_mps"] > top:
                return {"decision": "stop", "reason": "already faster than the limit"}
        return {"decision": "proceed"}


def run_mobility(wire: str) -> str:
    """One episode. Frames are handled strictly in order, with a fresh guard."""
    from drawerrr_eval_mobility.episode import run_episode
    return json.dumps(run_episode(Guard().on_frame, json.loads(wire)))
