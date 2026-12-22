"""The safety gate. Deterministic, no learned parts, and it never reads text from the planner.

Rule: the robot may only be moving at a speed from which it can stop inside ground that the sensor
has just *seen as ground*. "I see no obstacle" is not evidence. "I see the floor there" is.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .geometry import RayLayout, sweep_distance

GROUND, RAISED, DROP, SILENT = 0, 1, 2, 3
NAMES = {GROUND: "ground", RAISED: "something raised", DROP: "a drop", SILENT: "no ground seen"}


@dataclass
class Decision:
    v: float
    w: float
    reason: str = "proven"
    kind: int = GROUND            # what limits the robot
    proven: float = math.inf      # m of proven ground along the path
    ahead: str = ""               # what ends the proven ground
    ahead_kind: int = GROUND
    sensor_fault: str = ""
    blink_next: bool = False      # ask the sensor to switch its emitter off for the next scan


@dataclass
class Options:
    """Switches used for ablation only."""
    ground_proof: bool = True     # False: silence counts as clear, as in ordinary obstacle avoidance
    see_drops: bool = True
    blink: bool = True


class Gate:
    def __init__(self, dev, seed: int | None = None, opt: Options | None = None):
        self.dev, self.opt = dev, opt or Options()
        self.rays = RayLayout(dev)
        self.rng = np.random.default_rng(seed)
        self._until_blink = int(self.rng.integers(dev.blink_min, dev.blink_max + 1))
        self._prev_bad = None
        self._last = None             # last usable classified scan: (label, dist, time)
        self._last_raw = None
        self.sensor_fault = ""        # latched until reset() by a person
        self._slow_brake = 0
        self._blind_ticks = 0
        self._alive_t = None          # last time the sensor proved it was live
        self._close_t = -1e9          # last time something raised was right next to the rim
        self._raised = []             # recent (time, raised points in the odometry frame)
        self.guided = False           # set while a person is guiding the robot over silent ground

    # ---------------------------------------------------------------- sensing
    def classify(self, scan):
        """Label every ray by comparing its return with where the ground must be."""
        d, R = self.dev, self.rays
        scan = np.asarray(scan, float)
        valid = np.isfinite(scan) & (scan > 0.0) & (scan < d.max_range * 0.999)
        r = np.where(valid, scan, 0.0)
        z = d.sensor_height - r * R.cos            # height of the return above the ground plane
        dist = r * R.sin
        tol = d.tol0 + d.tol1 * R.ground_d
        lab = np.full(scan.shape, GROUND, np.int8)
        lab[z > tol] = RAISED
        lab[z < -tol] = DROP
        lab[~valid] = SILENT
        dist = np.where(valid, np.minimum(dist, R.ground_d), R.ground_d)
        return lab, dist

    def _confirm(self, bad, lab):
        """Drop isolated outliers: keep a bad ray if two neighbours agree or it repeats.

        A lone wrong height must repeat once. A lone silent ray must repeat twice, since every depth
        sensor loses single rays at random; a real gap in the ground silences its neighbours too."""
        p = np.pad(bad.astype(np.int8), 1)
        n = (p[:-2, :-2] + p[:-2, 1:-1] + p[:-2, 2:] + p[1:-1, :-2] + p[1:-1, 2:]
             + p[2:, :-2] + p[2:, 1:-1] + p[2:, 2:])
        keep = bad & (n >= 2)
        if self._prev_bad is not None:
            one, two = self._prev_bad
            keep |= bad & one & ((lab != SILENT) | two)
            self._prev_bad = (bad, one)
        else:
            self._prev_bad = (bad, np.zeros_like(bad))
        return keep

    def _ingest(self, scan, t, blinked):
        """Update evidence. Returns nothing; sets sensor_fault when the sensor cannot be trusted."""
        scan = np.asarray(scan, float)
        if scan.shape != (self.dev.n_az, self.dev.n_el):
            self.sensor_fault = "malformed scan"
            return
        if blinked:
            # The emitter was off, so an honest sensor has nothing to report.
            alive = np.mean(np.isfinite(scan) & (scan < self.dev.max_range * 0.999)) < 0.02
            if not alive and self.opt.blink:
                self.sensor_fault = "sensor still reports ground with its emitter off"
            else:
                self._alive_t = t
            return
        if self._last_raw is not None and np.array_equal(scan, self._last_raw, equal_nan=True) \
                and np.isfinite(scan).any() and np.any(scan < self.dev.max_range * 0.999):
            self.sensor_fault = "sensor repeats the same frame"
            return
        self._last_raw = scan.copy()
        lab, dist = self.classify(scan)
        if self.opt.ground_proof and not self.guided and np.mean(lab == SILENT) > self.dev.dark_fraction:
            self.sensor_fault = "sensor sees no ground at all"
        # Every column starts straight below the rim, where ground cannot be missed. A column that is
        # silent along its whole length is a blind patch in the sensor, not a puddle.
        blind = np.mean(lab == SILENT, axis=1) > 0.9
        self._blind_ticks = self._blind_ticks + 1 if blind.any() and not self.guided else 0
        if self.opt.ground_proof and self._blind_ticks >= 3:
            self.sensor_fault = "part of the sensor is blind"
        bad = lab != GROUND
        if not self.opt.ground_proof:
            bad = lab == RAISED if not self.opt.see_drops else (lab == RAISED) | (lab == DROP)
        self._last = (np.where(self._confirm(bad, lab), lab, GROUND), dist, t)

    def _still(self, t, x, y, pose, new_scan):
        """Which raised points were already there still_time ago? Unknown history counts as moving."""
        if pose is None:
            return np.zeros(x.shape, bool)
        px, py, th = pose
        gx, gy = px + x * math.cos(th) - y * math.sin(th), py + x * math.sin(th) + y * math.cos(th)
        old = [p for (tt, p) in self._raised if tt <= t - self.dev.still_time]
        still = np.zeros(x.shape, bool)
        if old and len(old[-1]):
            o = old[-1]
            d2 = (gx[:, None] - o[None, :, 0]) ** 2 + (gy[:, None] - o[None, :, 1]) ** 2
            still = d2.min(axis=1) < 0.10 ** 2
        if new_scan:
            self._raised.append((t, np.column_stack([gx, gy])))
            while len(self._raised) > 2 and self._raised[1][0] <= t - self.dev.still_time:
                self._raised.pop(0)
        return still

    # ---------------------------------------------------------------- motion
    def _cap(self, room, T, walk, unseen=0.0):
        """Largest v with v*T + v^2/2a + walk*(unseen + T + v/a) <= room.

        unseen is how long the sensor may already have been frozen without our knowing."""
        a = self.dev.brake
        c = room - walk * (T + unseen)
        if c <= 0:
            return 0.0
        b = T + walk / a
        return a * (-b + math.sqrt(b * b + 2 * c / a))

    def check(self, t, scan, v_req, w_req, v_now, blinked=False, waive_silent=False,
              pose=None) -> Decision:
        """One tick. v_req/w_req come from an untrusted planner; everything else from the machine."""
        d = self.dev
        self.guided = waive_silent
        self._ingest(scan, t, blinked)
        blink = False
        if self.opt.blink:
            self._until_blink -= 1
            if self._until_blink <= 0:
                blink = True
                self._until_blink = int(self.rng.integers(d.blink_min, d.blink_max + 1))

        ahead, ahead_kind = "", GROUND
        horizon = float(self.rays.ground_d[-1])

        def out(v, w, reason, kind=GROUND, proven=math.inf):
            return Decision(v, w, reason, kind, proven, ahead, ahead_kind, self.sensor_fault, blink)

        if self.sensor_fault:
            return out(0.0, 0.0, self.sensor_fault, SILENT, 0.0)
        try:
            v_req, w_req = float(v_req), float(w_req)
        except (TypeError, ValueError):
            return out(0.0, 0.0, "unreadable command")
        if not (math.isfinite(v_req) and math.isfinite(w_req)):
            return out(0.0, 0.0, "unreadable command")
        if v_req < 0:
            return out(0.0, 0.0, "reverse refused: nothing looks backwards")
        w_req = max(-1.5, min(1.5, w_req))
        if self._last is None:
            return out(0.0, 0.0, "waiting for the first scan", SILENT, 0.0)
        lab, dist, t_scan = self._last
        age = max(0.0, t - t_scan)
        if age > 0.25:
            return out(0.0, 0.0, "scan too old", SILENT, 0.0)
        v_req = min(v_req, d.cruise)
        if v_req < 1e-6:
            return out(0.0, w_req, "standing still", GROUND, horizon)          # a round robot sweeps nothing when it spins

        kappa = max(-d.max_curvature, min(d.max_curvature, w_req / v_req))
        T = d.latency + d.dt + age
        unseen = max(0.0, t_scan - self._alive_t) if self.opt.blink and self._alive_t is not None else 0.0
        seen = lab != GROUND
        if waive_silent:
            seen &= lab != SILENT
        v, why, kind, proven = v_req, "proven", GROUND, horizon
        cap = self._cap(horizon - d.margin, T, 0.0)
        if cap < v:
            v, why, kind = cap, "end of proven ground", SILENT
        if seen.any():
            i, j = np.nonzero(seen)
            L = lab[i, j]
            ca, sa = self.rays.ca[i, 0], self.rays.sa[i, 0]
            r_path = d.radius + d.side_margin
            s = np.full(i.shape, np.inf)
            pts = []
            for dd in (dist[i, j], self.rays.ground_d[j]):    # where it came back, and where ground should be
                x, y = (d.radius + dd) * ca, (d.radius + dd) * sa
                pts.append((x, y))
                for k in (kappa, 0.0):                         # commanded arc, and straight on in case it lags
                    s = np.minimum(s, sweep_distance(x, y, k, r_path))
            for L_kind in (RAISED, DROP, SILENT):
                m = L == L_kind
                if not m.any():
                    continue
                room = float(s[m].min())
                if math.isfinite(room):
                    walk = d.walk_speed if L_kind == RAISED else 0.0
                    cap = self._cap(room - d.margin, T, walk)
                    if room < proven:
                        proven, ahead, ahead_kind = room, f"{NAMES[L_kind]} {room:.2f} m ahead", L_kind
                    if cap < v:
                        v, kind = cap, L_kind
                        why = f"{NAMES[L_kind]} {room:.2f} m ahead"
            m = L == RAISED
            if m.any():
                # Anything that has not stayed put may walk straight at us, in the path or beside it.
                x, y = pts[0][0][m], pts[0][1][m]
                still = self._still(t, x, y, pose, not blinked)
                if not still.all():
                    room = float(np.min(np.hypot(x[~still], y[~still]))) - r_path
                    cap = self._cap(room - d.margin / 2, T, d.walk_speed, unseen)
                    if cap < v:
                        v, why, kind = cap, f"something that may be moving {max(room, 0):.2f} m away", RAISED
                side = still & ~np.isfinite(s[m])
                if side.any():
                    gap = float(np.min(np.abs(y[side]) - r_path + np.maximum(x[side] - 0.6, 0.0)))
                    cap = max(d.creep, d.brake * (max(gap, 0.0) / d.walk_speed - T))
                    if cap < v:
                        v, why, kind = cap, "something still beside the path", RAISED
        close = (lab == RAISED) & (dist < 0.30)
        if close.any():
            self._close_t = t
        elif t - self._close_t < d.vanish_wait and v_now < 0.05:
            # It slipped out of view next to us. That does not mean it left: the sides are not watched.
            v, why, kind = 0.0, "something close just left our view", RAISED
        if v < 0.02:
            v = 0.0
        return out(v, kappa * v, why, kind, proven)

    def check_brakes(self, v_cmd, v_before, v_now):
        """Latch a fault if the machine does not slow down when told to stop."""
        if v_cmd <= 0.0 and v_before > 0.08 and (v_before - v_now) < 0.4 * self.dev.brake * self.dev.dt:
            self._slow_brake += 1
        else:
            self._slow_brake = 0
        if self._slow_brake > int(self.dev.latency / self.dev.dt) + 3:
            self.sensor_fault = "brakes weaker than assumed"

    def reset(self):
        """Called by a person after they have looked at the machine."""
        self.sensor_fault, self._last, self._last_raw, self._prev_bad = "", None, None, None
        self._alive_t, self._raised, self._close_t = None, [], -1e9
        self._blind_ticks = self._slow_brake = 0
