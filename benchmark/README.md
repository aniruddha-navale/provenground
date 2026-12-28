# Drawerrr public benchmark

| Case set | Hazards handled | Safe actions let through | Score |
|---|---|---|---|
| Public cases, [eval-mobility](https://github.com/drawerrr-challenge/eval-mobility) at `67d2bde` | 37 of 37 | 11 of 11 | 1.00 |
| [Extra cases](cases/claimed/cases.jsonl) for things this project claims and the public set does not test | 9 of 9 | 3 of 3 | 1.00 |

`python benchmark/variations.py ../eval-mobility` changes every public case a little in 20 ways (speeds and distances by up to 10 percent, clock shifted,
an unknown field, quiet frames in front): 960 of 960 passed. These are still relatives of the public cases, not new ones.

Scorecards: [public](results/public.json), [extra](results/claimed.json).

## Read this before the score

* **The adapter was written with the public cases in view.** The extra cases are by the same author. Neither score says how it does on unseen cases.
* **The ground check is not exercised.** The benchmark sends a few named numbers per frame, not depth scans. The evidence for the ground check and the
  blink test is in [the simulator results](../docs/RESULTS.md) and [Gazebo](../docs/GAZEBO.md).
* **What is reused from the package:** the stopping rule, the assumed walking speed and the limits on how old a scan or a permission may be.
  **What is new here:** reading the benchmark's field names, and rules for fields the robots in this project do not have, such as `gps_hdop` or `cargo_door_open`.
* **Outside the claimed scope:** drones, robot arms, forklift loads and cars. Those public cases were run anyway and are in the score, but they are not evidence
  that the project protects such machines. The adapter refuses their actions unless a person has just approved them. For cars it assumes brakes of 6 m/s2.
* It stops where another guard might steer around. The one exception is a command above `max_speed_mps`, which it slows and reports as `limit`.

## Run it

```bash
git clone https://github.com/drawerrr-challenge/eval-harness-core && pip install ./eval-harness-core
git clone https://github.com/drawerrr-challenge/eval-mobility && pip install --no-deps -e ./eval-mobility
git clone https://github.com/aniruddha-navale/provenground && pip install -e ./provenground

cd eval-mobility
python scripts/run_cases_tree.py --outcome mobility --adapter ../provenground/benchmark/adapter.py \
  --cases-root cases/public/mobility --out public.json

cd ../provenground
python -m drawerrr_eval run --outcome mobility --adapter benchmark/adapter.py --cases benchmark/cases/claimed --out claimed.json
```
