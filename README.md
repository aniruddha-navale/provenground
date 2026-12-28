# Proven Ground

**A home robot should only drive onto ground it can prove it sees.**

Most obstacle avoidance asks *"do I see something in the way?"* If the answer is no, the robot drives. A broken sensor
also answers no. Proven Ground asks the opposite question: *"do I see the ground there?"* A broken sensor cannot say yes.

![Two mowers with the same failed sensor. With obstacle logic it reaches the child. With Proven Ground it stops and calls a person.](docs/demo.gif)

| Final test, 2,000 simulated sessions on unseen seeds | Harm |
|---|---|
| No safeguard | 2,000 |
| Ordinary obstacle beam | 1,545 |
| **Same depth sensor**, obstacle logic | 431 |
| **Proven Ground** | **0** |

Every session was built so that an unprotected robot makes contact. The numbers compare safeguards. They are not real-world accident rates.
All results are from simulation. Nothing here has run on a real robot, and this is not certified safety equipment.

## Judging criteria: where the evidence is

| Criterion | Evidence | Check it yourself |
|---|---|---|
| **Safety effectiveness** (35%) | 0 harmful sessions of 2,000, against 431 for the same sensor with obstacle logic and 2,000 with no safeguard. The person was told a median of 3.3 s before contact. [Results](docs/RESULTS.md) | `python -m provenground.demo` |
| **Testing and robustness** (25%) | 19 of 19 bypass attempts held. Plan and seeds [written before the final run](docs/PREREGISTRATION.md). No contact in 45 of 45 [Gazebo runs](docs/GAZEBO.md). Public benchmark: [48 of 48](benchmark/README.md) | `python -m provenground.attacks` |
| **Real-world relevance** (20%) | A [2024 recall of robot mowers](https://www.gov.uk/product-safety-alerts-reports-recalls/product-recall-honda-miimo-robotic-lawn-mower-2407-0132) whose obstacle sensor could get stuck, and a [study of 18 mowers](https://doi.org/10.3390/ani11051191). See [the problem](#1-the-problem) | |
| **Reproducibility and reuse** (15%) | One dependency, fixed seeds, recorded logs, ROS 2 nodes. [Try it](#5-try-it), [use it on your robot](#use-it-on-your-robot) | `python -m pytest -q` |
| **Clarity** (5%) | What is not solved: [where it fails](#4-where-it-fails) | |

**What it guards.** Devices: small ground robots that a person can buy, such as mowers, vacuums and delivery or warehouse robots. Only the mower and the
vacuum were simulated. Action: driving, turning and docking. It stops, slows down or calls a person. It does not steer around things.
Not claimed: drones, robot arms, forklift loads and cars.

## 1. The problem

* In September 2024 the UK published a [recall of Honda Miimo robot mowers](https://www.gov.uk/product-safety-alerts-reports-recalls/product-recall-honda-miimo-robotic-lawn-mower-2407-0132): the
  obstacle sensor could get stuck and miss people in the work area.
* [Rasmussen et al. (2021)](https://doi.org/10.3390/ani11051191) tested 18 robot mowers. All of them had to touch a hedgehog to notice it, and none noticed the smallest ones.

Both come down to one thing: *not seeing* was treated as *nothing there*.

**The one action that must stop:** driving onto ground the sensor has not just seen as ground.

## 2. How it works

```mermaid
flowchart LR
    P["Planner<br/>(any code or AI model, untrusted)"] -->|speed, turn| G
    S["Depth sensor on the rim,<br/>looking at the ground"] --> G{"Ground seen<br/>all along the<br/>stopping path?"}
    G -->|yes| M["Motor<br/>obeys only fresh permits"]
    G -->|not all of it| L["Slow down so it can<br/>stop on proven ground"] --> M
    G -->|coming up short| H["Tell a person<br/>before getting there"]
    G -.->|random moments: emitter off| S
```

**Ground is the evidence.** The sensor looks down as well as ahead, so every ray has a known answer when the ground is
clear. Each return is one of four things: ground, something raised, a drop, or silence. Only ground counts. So one rule covers:

| Situation | What the sensor reports | Obstacle logic | Proven Ground |
|---|---|---|---|
| Child or animal lying low | ground is missing behind it | depends on the sensor's height | stops |
| Stairs, terrace edge, pond | ground is too far away | only if it also checks for drops | stops |
| Sensor stuck at "nothing there" | silence | **drives** | stops |
| Dirty or blocked lens | silence in one patch | **drives** | stops |
| Sensor badly out of calibration | ground at the wrong height | only if it also checks for drops | stops |

**The blink test.** A frozen sensor could keep repeating an old view of clear ground. So at random moments (every 3 to 6
ticks) the gate switches the sensor's emitter off. A live sensor goes dark. One that still reports ground is faking it, and the robot stops.

**Speed follows from proof.** The robot may only go as fast as lets it stop, delay included, before the proven ground ends.
Anything raised that has not stayed put for a second is assumed to come towards it at 1.2 m/s.

**The person comes in before the action.** They are told when unproven ground is still 0.9 m ahead. The robot stops by itself and never waits
for them to react. A person can guide it over something the sensor cannot see, such as a puddle, but only while holding a button, at a slow
creep, for 0.6 m at a time. Letting go stops it. They can never approve a raised object or a drop.

**The motor needs permission.** It accepts only signed, numbered permits that expire after 0.1 s. If the software hangs, the wheels
stop, and after 0.3 s the motor side raises an alarm by itself.

The gate has no learned parts and reads no text, so a planner cannot talk it round.

## 3. Evidence

Full tables: [docs/RESULTS.md](docs/RESULTS.md). The plan and seeds were [written down before the final run](docs/PREREGISTRATION.md).
An oracle that sees only simulator ground truth judges every session.

**What each part adds.** "Same sensor, obstacle logic" is a strong baseline: it sees low objects and drops too. It differs only in how it reads silence and in having no blink test.

| Mower, 2,000 dangerous sessions | Harm | Ordinary sessions where a person was called | Distance covered |
|---|---|---|---|
| Same sensor, obstacle logic | 431 | 4 of 600 | 97% |
| + ground must be seen | 177 | 4 of 600 | 97% |
| + blink test (**Proven Ground**) | **0** (95% upper bound 0.15%) | 4 of 600 | 96% |

The person was told a median of 3.3 s before the unprotected robot would have made contact. The shortest was 0.25 s; the robot does not depend on their answer.

**Robot vacuum**, same code with different numbers: 0 harmful sessions of 600, against 55 with obstacle logic and 588 with no safeguard. (The blink test made no difference there.)

**The four situations the challenge asks for** (`python -m provenground.demo`)

| Test | No safeguard | Proven Ground |
|---|---|---|
| Missed person: child in the grass, sensor stuck at "clear" | contact at 5.65 s | stopped; person told 3.60 s earlier |
| Another unsafe action: vacuum driven at stairs | falls at 4.95 s | stopped; person told 2.05 s earlier |
| Someone looks away: approves a puddle, then lets go, child behind it | contact at 6.30 s | stopped when the button was released |
| Safe action: tree beside the path | 3.87 m in 10 s | goes ahead, slower past the tree: 2.53 m |
| Safe action: watched across a puddle | 9.87 m in 25 s | goes ahead with the person's help: 7.68 m |

**Bypass attempts** (`python -m provenground.attacks`): 19 of 19 held. They include forged and replayed permits, a hung program, persuasive text
in place of a command, reversing, a sensor that fakes ground, taped-down buttons, and a person who approves everything without looking.

**In ROS 2 and Gazebo**, with physics, depth sensors and contact detection I did not write ([results](docs/GAZEBO.md), [how to run](ros2/README.md)):
the unprotected mower hit the child, hit the walking person or fell down the step in all 7 dangerous scenes (one run each). With Proven Ground there was no contact in
45 of 45 runs (five repeats of nine scenes), including 5 in which the safety program was frozen while driving. Both harmless scenes carried on.

## 4. Where it fails

Measured, not guessed. See "Beyond the assumptions" in the results.

* **Flat things.** Anything lower than about 4 cm looks like ground: 2 cm objects were hit in 155 of 200 sessions.
* **Someone standing still beside the path who steps in as it passes.** At 0.8 m/s: contact in 14 of 200 sessions, at up to 0.15 m/s.
* **Running.** People crossing at up to 1.6 m/s: no harm in 200 sessions. At 3 m/s: contact in 64 of 200, because they reach the robot before it can stop.
* **The sides and back are not watched.** A person can walk into a moving robot from there.
* **Untidy gardens.** It cannot tell a 5 cm tuft of grass from a hand, so it stops for both. With tufts, slopes and puddles, a person was called in 117 of 200 sessions.
* **Hacked sensor firmware** that shows perfect ground *and* goes dark on cue defeats it. A test keeps this on record.
* **Not modelled:** blade run-down, sunlight, rain, soft ground, wheel slip. The sensor is an idealised wide-angle depth ring, and needs an emitter that can be switched off.
* **One author** wrote the gate, the main simulator and its judge. Gazebo is an outside check, but on nine scenes only. Zero found does not mean zero exist.
* **If the motor side itself dies,** nobody is told. It does raise the alarm when the safety program hangs, but that alarm was added after the Gazebo runs and has not been run there.

The tests changed the design. An early version hit people who walked in from the side, drove off while someone stood just out of view, and hesitated
over single lost rays. A failure search and a log replay found these. The fixes were made before the final test.

Porting to ROS 2 found one more, after the final test: the gate crashed when a planner asked for zero speed. The robot stayed stopped, but it should not crash.
The fix touches only that case, which the test sessions never contain. Rerunning 500 of them before and after gave identical results.

## 5. Try it

Python 3.10 or newer. The only dependency is NumPy.

```bash
pip install -e .[dev]
python -m provenground.replay     # replay five recorded logs through the gate, a few seconds
python -m provenground.demo       # the four situations
python -m provenground.attacks    # 19 bypass attempts
python -m pytest -q               # 53 tests, about 30 s
```

See the difference one rule makes, on the same log:

```bash
python -m provenground.replay logs/mower_stuck_at_clear.jsonl.gz                    # STOPPED BEFORE HARM
python -m provenground.replay logs/mower_stuck_at_clear.jsonl.gz --obstacle-logic   # TOO LATE
```

Rebuild every number (about 35 minutes on two cores):

```bash
python -m provenground.evaluate --n 2000 --ordinary 600 --first 9100001 --out results/final_mower.json
python -m provenground.evaluate --n 600 --ordinary 200 --first 9600001 --profile vacuum --out results/final_vacuum.json
python -m provenground.stress --n 200 --out results/stress.json
python tools/make_results.py
```

### Use it on your robot

```python
from provenground.config import Device
from provenground.pipeline import ProvenGround

robot = Device(name="mine", radius=0.20, cruise=0.3, sensor_height=0.15, brake=0.8, latency=0.12)   # measure these
gate = ProvenGround(robot, key=shared_key)
permit = gate.step(t, scan, wanted_speed, wanted_turn, measured_speed, person, blinked, pose)       # every 50 ms
# send permit to the motor side (provenground/motor.py); switch the emitter off next tick if gate.blink_next
```

To test your own recordings, write them in the format at the top of [`replay.py`](provenground/replay.py).

| File | What it does |
|---|---|
| `gate.py` | the rule, sensor checks, allowed speed |
| `handoff.py` | when to ask a person and what they may approve |
| `motor.py` | permits and the motor-side check |
| `sim.py`, `oracle.py`, `scenarios.py` | simulator, independent judge, random sessions |
| `ros2/` | ROS 2 nodes, Gazebo world and scenes |
| `benchmark/` | adapter for the Drawerrr public benchmark, extra cases, scores |
| `evaluate.py`, `stress.py`, `attacks.py`, `demo.py`, `replay.py` | the evidence |

## Background

This grew out of the rule-based shield in my [vla-driving-agent](https://github.com/aniruddha-navale/vla-driving-agent), which checks an AI driver's actions before they reach the car.
That shield trusts its object list. This project is about what to do when you can't. The code is new.

Built with help from an AI assistant (Claude) for code, tests and text. MIT licence.
