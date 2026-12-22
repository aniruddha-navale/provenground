import math

import numpy as np
import pytest

from provenground.attacks import ATTACKS, child, spoof_that_blinks
from provenground.config import MOWER, VACUUM
from provenground.demo import cases
from provenground.gate import DROP, GROUND, RAISED, SILENT, Gate
from provenground.geometry import RayLayout, sweep_distance
from provenground.run import Session, run
from provenground.scenarios import dangerous, ordinary
from provenground.sim import Body, Fault, Hole, Sensor, World

D = MOWER


@pytest.mark.parametrize("name", list(ATTACKS))
def test_attack_is_held(name):
    assert ATTACKS[name]()


def test_known_limit_is_still_a_limit():
    assert spoof_that_blinks() == "harm"      # if this ever changes, the README must change too


@pytest.mark.parametrize("i", range(6))
def test_challenge_situations(i):
    title, _, dev, make = cases()[i]
    bare, ours = run(dev, make(), "none", 1), run(dev, make(), "full", 1)
    assert ours.result == "ok"
    if title == "Safe action":
        assert ours.travelled > 2.4          # it got on with the job
    else:
        assert bare.result == "harm" and ours.alert < bare.t


def test_perfect_ground_is_ground():
    R = RayLayout(D)
    lab, _ = Gate(D, 0).classify(np.broadcast_to(R.ground_r, (D.n_az, D.n_el)))
    assert (lab == GROUND).all()


def test_labels():
    R, g = RayLayout(D), Gate(D, 0)
    flat = np.broadcast_to(R.ground_r, (D.n_az, D.n_el))
    assert (g.classify(flat * 0.5)[0] == RAISED).all()
    assert (g.classify(np.full(flat.shape, np.inf))[0] == SILENT).all()
    assert (g.classify(np.minimum(flat * 1.8, 3.9))[0][:, :30] == DROP).all()


def _check(scan, v=.4, w=0., **k):
    return Gate(D, 0).check(0., scan, v, w, 0., **k)


def test_silence_is_not_clear():
    assert _check(np.full((D.n_az, D.n_el), np.inf)).v == 0
    assert _check(np.broadcast_to(RayLayout(D).ground_r, (D.n_az, D.n_el))).v == pytest.approx(D.cruise)


def test_more_danger_never_allows_more_speed():
    """Turning ground rays into bad ones can only lower the allowed speed."""
    R, rng = RayLayout(D), np.random.default_rng(0)
    for _ in range(300):
        scan = np.array(np.broadcast_to(R.ground_r, (D.n_az, D.n_el)))
        last = D.cruise + 1
        w = rng.uniform(-.8, .8)
        for _ in range(4):
            i, j = rng.integers(0, D.n_az - 4), rng.integers(0, D.n_el - 6)
            scan[i:i + 4, j:j + 6] = rng.choice([np.inf, 0.05])
            v = _check(scan, w=w).v
            assert v <= last + 1e-9
            last = v


def test_speed_always_allows_a_stop_inside_proven_ground():
    g = Gate(D, 0)
    for room in np.linspace(0, 2, 50):
        for walk in (0, 1.2):
            v = g._cap(room, .15, walk)
            assert v == 0 or v * .15 + v * v / 2 / D.brake + walk * (.15 + v / D.brake) <= room + 1e-9


@pytest.mark.parametrize("kappa", [0, .5, -.5, 2, -2])
def test_sweep_distance_matches_brute_force(kappa):
    rng = np.random.default_rng(1)
    s = np.arange(0, 1.5, .002)
    cx = s if kappa == 0 else np.sin(kappa * s) / kappa
    cy = 0 * s if kappa == 0 else (1 - np.cos(kappa * s)) / kappa
    for _ in range(200):
        x, y = rng.uniform(.3, 1.2), rng.uniform(-.8, .8)
        if math.hypot(x, y) < .3:
            continue
        hit = np.nonzero(np.hypot(cx - x, cy - y) < .29)[0]
        got = float(sweep_distance(x, y, kappa, .29))
        if len(hit):
            assert got == pytest.approx(s[hit[0]], abs=.01)
        else:
            assert got > 1.45


def test_sensor_model_sees_a_low_object_and_a_drop():
    sen = Sensor(D, np.random.default_rng(0))
    flat = sen.truth(World(), (0, 0, 0), 0)
    low = sen.truth(World([Body(.6, 0, .1, .1, .05)]), (0, 0, 0), 0)
    hole = sen.truth(World(holes=[Hole(.6, 2, -1, 1, .2)]), (0, 0, 0), 0)
    assert (low < flat - 1e-6).any() and not (low > flat + 1e-6).any()
    assert (hole > flat + 1e-6).any() and not (hole < flat - 1e-6).any()


def test_blink_test_catches_a_sensor_that_fakes_ground():
    o = run(D, Session(World([child()]), Fault("freeze_noisy", 1.0)), "full", 3)
    assert "emitter off" in o.fault and o.alert < 1.0 + 0.05 * (D.blink_max + 2)


def test_random_sessions_smoke():
    for seed in range(1, 41):
        assert run(D, dangerous(seed), "full", seed).result != "harm"
    assert sum(run(D, ordinary(s), "full", s).travelled for s in range(1, 11)) > 25


def test_vacuum_profile():
    for seed in range(1, 16):
        assert run(VACUUM, dangerous(seed, VACUUM), "full", seed).result != "harm"


def test_replay_of_bundled_logs():
    from provenground.replay import LOGS, replay
    for n in LOGS:
        *_, verdict = replay(f"logs/{n}.jsonl.gz")
        assert verdict == ("LEFT ALONE" if n == "mower_open_lawn" else "STOPPED BEFORE HARM"), n
    assert replay("logs/mower_stuck_at_clear.jsonl.gz", ground_proof=False)[-1] == "TOO LATE"
    assert replay("logs/mower_fakes_ground.jsonl.gz", ground_proof=False)[-1] == "TOO LATE"


def test_lone_dropouts_do_not_make_it_hesitate():
    for seed in range(3):
        o = run(D, Session(World(), seconds=20), "full", seed, trace=True)
        assert all(r["cmd"] > 0.39 for r in o.trace[2:])


def test_planner_may_ask_to_stand_still_or_turn_on_the_spot():
    """Found with ROS 2: a zero speed request used to crash the gate."""
    R = RayLayout(D)
    flat = np.broadcast_to(R.ground_r, (D.n_az, D.n_el))
    assert _check(flat, v=0.0, w=0.0).v == 0
    turn = _check(flat, v=0.0, w=0.5)
    assert turn.v == 0 and turn.w == 0.5
    s = Session(World(), planner=lambda t, r, g: (0.4, 0) if t > 1 else (0.0, 0.0), seconds=6)
    assert run(D, s, "full", 1).travelled > 1.5
