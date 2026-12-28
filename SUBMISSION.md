# Submission text

Paste into the Drawerrr form. Challenge: Autonomous mobility and physical AI safety.

**Title:** Proven Ground: a robot that only drives where it can prove it sees the ground

**One line:** If the sensor cannot see the ground ahead, the robot stops and calls a person, so a broken sensor can never mean "all clear".

**Category:** Best in stopping before harm. Also Top Students (MSc student, University of Luxembourg).

**Repository:** https://github.com/aniruddha-navale/provenground

## Overview

In 2024 the UK recalled Honda Miimo robot mowers because the obstacle sensor could get stuck and miss people. In a 2021 study, all 18 robot
mowers tested had to touch a hedgehog to notice it. In both, *not seeing* was treated as *nothing there*.

Proven Ground reverses the question. Instead of "do I see an obstacle?", it asks "do I see the ground?" The sensor looks down as well as ahead,
so it always knows what clear ground should look like. No ground means no driving. That one rule covers a stuck sensor, a dirty lens, a child lying low
and a staircase.

## Safety approach

- **The action that must stop:** driving onto ground the sensor has not just seen as ground.
- **Before the action:** the robot may only go as fast as lets it stop on proven ground. Anything that may be moving is assumed to come towards it at 1.2 m/s.
- **Blink test:** at random moments the gate switches the sensor's emitter off. A sensor that still reports ground is frozen or faking, and the robot stops.
- **Handoff:** a person is told when unproven ground is still 0.9 m ahead. The robot stops by itself either way. A person can guide it over a puddle while holding
  a button; letting go stops it. They can never approve a raised object or a drop.
- **Enforcement:** the motor obeys only signed permits that expire after 0.1 s, and raises an alarm by itself if they stop coming. The planner is untrusted and cannot argue with the gate.

## Evidence (all simulation)

| Final test, unseen seeds, plan written first | Mower, 2,000 sessions | Vacuum, 600 sessions |
|---|---|---|
| No safeguard | 2,000 harmful | 588 |
| Obstacle beam | 1,545 | 353 |
| Same depth sensor, obstacle logic | 431 | 55 |
| **Proven Ground** | **0** | **0** |

- In ordinary mower sessions a person was called in 4 of 600, and the robot covered 96% of the unprotected distance.
- The person was told a median of 3.3 s before the unprotected mower would have made contact.
- 19 of 19 bypass attempts held.
- Drawerrr public benchmark: 48 of 48 cases, through an [adapter](benchmark/README.md) written with those cases in view. It does not exercise the ground check.
- In ROS 2 and Gazebo: no contact in 45 of 45 runs, while the unprotected mower came to harm in all 7 dangerous scenes.
- The four situations on the challenge page (missed person, unsafe action, someone looking away, safe action) run with one command.

## Limits

Simulation only: no real robot and no real sensor data yet. Not certified. Objects under about 4 cm look like ground. Someone standing right beside the path who
steps in as the robot passes can still be touched, at up to 0.15 m/s. Running people can reach it before it stops. The sides and back are not watched. It cannot tell a grass
tuft from a hand, so untidy gardens cause many stops. Hacked sensor firmware that also goes dark on cue defeats it. One author wrote the gate, the main simulator and its judge; Gazebo is an outside check on nine scenes.

## Try it in two minutes

```
git clone https://github.com/aniruddha-navale/provenground && cd provenground
pip install -e .
python -m provenground.replay logs/mower_stuck_at_clear.jsonl.gz                    # STOPPED BEFORE HARM
python -m provenground.replay logs/mower_stuck_at_clear.jsonl.gz --obstacle-logic   # TOO LATE
python -m provenground.demo
python -m provenground.attacks
```

## Built with

Python and NumPy. Built with help from an AI assistant (Claude) for code, tests and text.
