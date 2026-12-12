# Phase 2: Neural Braking Policy — Evaluation Report

**Date:** 2026-12-11
**Network:** MLP 146→64→32→1, 11,521 params, trained on 117,699 ticks (18 episodes)
**Best val loss:** 0.0031 (MSE 0.0031, safety penalty 0.00004), epoch 240/300 (early stop 280)

## Rig D road envelope filter

Rig D (5 cameras + 4 LiDAR + 2 radar) previously detected phantom obstacles from roadside
kerbs, posts and buildings. Fixed with a `RoadEnvelope` class in `perception/rigs.py` that
projects sensor points to world coordinates using the LANE centreline from `sitl/scenarios.py`
and drops points outside the drivable corridor (own lane + oncoming lane ± 0.3m margin).

**Rig D now works for both clear and single-obstacle scenarios.**

## Results: Network braking (18-episode weights)

| Episode | Rig | Reached | Clearance (m) | Avg Speed (km/h) | hug.pl |
|---------|-----|---------|---------------|-------------------|--------|
| single s0 | A | Yes | 1.559 | 8.74 | PASS |
| single s1 | A | Yes | 1.182 | 8.74 | PASS |
| single s2 | A | Yes | 1.345 | 8.95 | PASS |
| single s0 | D | Yes | 1.537 | 7.49 | PASS |
| single s1 | D | Yes | 1.329 | 7.39 | PASS |
| single s2 | D | Yes | 1.336 | 7.37 | PASS |
| chicane s0 | A | No (collision) | 0.007 | 9.22 | PASS* |
| chicane s1 | A | No (collision) | 0.006 | 9.17 | PASS* |
| chicane s2 | A | No (collision) | 0.013 | 9.26 | PASS* |

*hug.pl grades braking rules only; collision is a lateral steering failure, not a braking failure.

## Summary

- **Single obstacle (6/6 PASS):** Network reaches goal on both rig A (cameras) and rig D
  (cameras + LiDAR + radar with envelope filter). Clearance 1.18–1.56m, speed 7.4–9.0 km/h.
- **Chicane (3/3 COLLISION):** Same result as base policy. Root cause is AVOID_MARGIN 1.92m
  being too wide for a 3.35m lane with a +0.8m offset obstacle — BendyRuler can't find a
  path between the obstacle and the kerb. This is Phase 1's known deadlock: no single
  AVOID_MARGIN satisfies both lateral passing and head-on stopping.
- **hug.pl grading:** 0 bad_pass, 0 bad_brake across all 9 episodes.
- **Network vs base policy:** Equivalent performance on single-obstacle; both inherit the
  chicane lateral steering limitation.

## Chicane collision diagnosis

The first chicane obstacle sits at d=40m, lateral +0.8m from lane centre. With AVOID_MARGIN
1.92m, BendyRuler needs 1.92m clearance to pass. The left kerb is at -1.675m from centre.
Available space: 3.35m lane - 0.8m obstacle offset - obstacle radius = ~2.2m total, minus
the cart width. BendyRuler can't find a valid path and drives into the obstacle.

The camera sees the obstacle at ~16m range. The base policy (and network) brakes from 3.5 to
~3.0 m/s, but even at 1 m/s BendyRuler would still collide — the geometry doesn't work at
AVOID_MARGIN 1.92m.

**Fix requires:** reducing AVOID_MARGIN (ask-first per plan rules) or a lateral planner that
can dynamically adjust margin based on obstacle geometry.

## Open

1. Chicane needs AVOID_MARGIN change — blocked on ask-first
2. Rig D chicane not yet tested (would have same lateral issue)
3. parked_car and car_then_can scenarios not yet evaluated
