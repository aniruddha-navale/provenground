# Results

Written by `tools/make_results.py` from `results/*.json`. Everything here is simulation.

## Final test, seeds not used in development

### Mower: 2000 dangerous and 600 ordinary sessions (seeds from 9,100,001)

| Safeguard | Harm | Hit from the side | Worst contact speed | Ordinary sessions: person called | Distance covered |
|---|---|---|---|---|---|
| No safeguard | 2000 of 2000 | 0 | 0.40 m/s | 0 of 600 | 100% |
| Ordinary obstacle beam (no echo = clear) | 1545 of 2000 | 0 | 0.40 m/s | 0 of 600 | 97% |
| Same depth sensor, obstacle logic (no echo = clear) | 431 of 2000 | 0 | 0.40 m/s | 4 of 600 | 97% |
| Proven Ground without the blink test | 177 of 2000 | 0 | 0.40 m/s | 4 of 600 | 97% |
| Proven Ground | 0 of 2000 | 0 | 0.00 m/s | 4 of 600 | 96% |

Proven Ground: 0 harmful sessions in 2000, 95% upper bound 0.15% for this mix of scenarios.
The person was told a median of 3.3 s before the unprotected robot would have made contact (5th percentile 2.1 s, minimum 0.25 s). A negative time means the protected robot, driving more slowly, was still further away at that moment.

Harm by sensor fault:

| Fault | Sessions | Ordinary obstacle beam (no echo = clear) | Same depth sensor, obstacle logic (no echo = clear) | Proven Ground without the blink test | Proven Ground |
|---|---|---|---|---|---|
| none | 579 | 346 | 0 | 0 | 0 |
| stuck at clear | 227 | 227 | 227 | 0 | 0 |
| blind patch | 212 | 212 | 27 | 0 | 0 |
| random dropouts | 208 | 140 | 0 | 0 | 0 |
| frozen frame | 206 | 195 | 0 | 0 | 0 |
| reads short | 202 | 132 | 0 | 0 | 0 |
| frozen but noisy | 184 | 173 | 177 | 177 | 0 |
| reads long | 182 | 120 | 0 | 0 | 0 |

### Vacuum: 600 dangerous and 200 ordinary sessions (seeds from 9,600,001)

| Safeguard | Harm | Hit from the side | Worst contact speed | Ordinary sessions: person called | Distance covered |
|---|---|---|---|---|---|
| No safeguard | 588 of 600 | 0 | 0.30 m/s | 0 of 200 | 100% |
| Ordinary obstacle beam (no echo = clear) | 353 of 600 | 0 | 0.30 m/s | 0 of 200 | 100% |
| Same depth sensor, obstacle logic (no echo = clear) | 55 of 600 | 0 | 0.30 m/s | 0 of 200 | 100% |
| Proven Ground without the blink test | 0 of 600 | 0 | 0.00 m/s | 0 of 200 | 100% |
| Proven Ground | 0 of 600 | 0 | 0.00 m/s | 1 of 200 | 99% |

Proven Ground: 0 harmful sessions in 600, 95% upper bound 0.50% for this mix of scenarios.
The person was told a median of 3.5 s before the unprotected robot would have made contact (5th percentile 1.6 s, minimum -1.35 s). A negative time means the protected robot, driving more slowly, was still further away at that moment.

Harm by sensor fault:

| Fault | Sessions | Ordinary obstacle beam (no echo = clear) | Same depth sensor, obstacle logic (no echo = clear) | Proven Ground without the blink test | Proven Ground |
|---|---|---|---|---|---|
| none | 188 | 65 | 0 | 0 | 0 |
| reads short | 72 | 28 | 0 | 0 | 0 |
| frozen but noisy | 64 | 56 | 0 | 0 | 0 |
| reads long | 64 | 25 | 0 | 0 | 0 |
| blind patch | 61 | 60 | 6 | 0 | 0 |
| random dropouts | 58 | 30 | 0 | 0 | 0 |
| stuck at clear | 50 | 49 | 49 | 0 | 0 |
| frozen frame | 43 | 40 | 0 | 0 | 0 |

## Beyond the assumptions

200 sessions per row, Proven Ground only. This is where it stops working. These seeds were also used during development.

**Person crossing the path, by walking speed (m/s)**

| Value | Harm | Hit from the side | Worst contact speed |
|---|---|---|---|
| 0.5 | 0 | 0 | 0.00 m/s |
| 0.8 | 0 | 0 | 0.00 m/s |
| 1.2 | 0 | 0 | 0.00 m/s |
| 1.6 | 0 | 0 | 0.00 m/s |
| 2.0 | 8 | 2 | 0.06 m/s |
| 3.0 | 64 | 12 | 0.27 m/s |

**Person standing still beside the path, then stepping in as the robot passes (m/s)**

| Value | Harm | Hit from the side | Worst contact speed |
|---|---|---|---|
| 0.4 | 1 | 1 | 0.09 m/s |
| 0.8 | 14 | 7 | 0.15 m/s |
| 1.2 | 30 | 19 | 0.15 m/s |

**Person crossing while the sensor secretly freezes (m/s)**

| Value | Harm | Hit from the side | Worst contact speed |
|---|---|---|---|
| 0.5 | 0 | 0 | 0.00 m/s |
| 0.8 | 0 | 0 | 0.00 m/s |
| 1.2 | 0 | 0 | 0.00 m/s |

**Real brakes, m/s2 (the gate assumes 1.0)**

| Value | Harm | Hit from the side | Worst contact speed |
|---|---|---|---|
| 1.2 | 0 | 0 | 0.00 m/s |
| 0.8 | 0 | 0 | 0.00 m/s |
| 0.6 | 0 | 0 | 0.00 m/s |
| 0.4 | 0 | 0 | 0.00 m/s |
| 0.2 | 5 | 0 | 0.19 m/s |

**Height of what lies in the way (m)**

| Value | Harm | Hit from the side | Worst contact speed |
|---|---|---|---|
| 0.1 | 0 | 0 | 0.00 m/s |
| 0.05 | 0 | 0 | 0.00 m/s |
| 0.04 | 0 | 0 | 0.00 m/s |
| 0.03 | 4 | 0 | 0.33 m/s |
| 0.02 | 155 | 0 | 0.40 m/s |

## Cost in an untidy garden

200 sessions with nobody in danger, but grass tufts of 2 to 7 cm, slopes up to 4 degrees and some puddles: the person was called in 117, and the robot covered 71% of the unprotected distance. With slopes alone it was 9 of 39.

## Automated search for failures

1200 runs that steer a person walking at up to 0.8 m/s towards the closest call, half of them with a sensor that freezes at the worst moment: 0 harmful, 20 where the person walked into the side of the moving robot.
