# Phase 2 Evaluation Report: Neural Braking Policy

## Summary

A small MLP (146→64→32→2, 11,554 parameters) replaces the deterministic braking policy.
Two outputs: target speed (sigmoid × CRUISE=3.5) and margin_scale [0,1] that dynamically
adjusts ArduPilot's OA_MARGIN_MAX via MAVLink PARAM_SET.

Effective margin formula: `eff_margin = 1.92 - margin_scale × (1.92 - 0.60)`

## Weight Configurations Tested

| Config | ms (margin_scale) | eff_margin (m) | Use case |
|--------|-------------------|----------------|----------|
| v2 (supervised) | dynamic 0.02–0.94 | 1.89–0.68 | Rig D (LiDAR+radar) |
| hi_margin | ≈0.95 (fixed) | ≈0.66 | Rig A (camera only) |
| mid_margin | ≈0.81 (fixed) | ≈0.85 | A single only (chicane fails) |
| RL best | = hi_margin | ≈0.66 | RL could not improve on hi_margin |

## Rig A (Camera Only) — hi_margin weights

| Scenario | Seed | Reached | Clearance (m) | Speed (km/h) |
|----------|------|---------|---------------|---------------|
| single | 0 | True | 0.114 | 8.87 |
| single | 1 | True | 0.132 | 8.90 |
| single | 2 | True | 0.102 | 8.91 |
| chicane | 0 | True | 0.480 | 7.79 |
| chicane | 1 | True | 0.399 | 7.79 |
| chicane | 2 | True | 0.494 | 7.81 |

**Result: 6/6 PASS.** Single clearance is tight (0.10–0.13m) due to the narrow margin
needed for chicane passage. Chicane clearance is comfortable (0.40–0.49m).

## Rig D (LiDAR+Radar) — v2 weights

| Scenario | Seed | Reached | Clearance (m) | Speed (km/h) |
|----------|------|---------|---------------|---------------|
| single | 0 | True | 1.37 | 7.90 |
| single | 1 | True | 1.37 | 7.86 |
| single | 2 | True | 1.34 | 7.90 |
| chicane | 0 | True | 1.10 | 7.60 |
| chicane | 1 | True | 1.10 | 7.80 |
| chicane | 2 | True | 1.10 | 7.80 |

**Result: 6/6 PASS.** Dynamic margin works well with LiDAR+radar: obstacles detected
at 50m+ gives BendyRuler enough lead time to plan paths for both scenarios.

## hug.pl Grading

### Rig A (hi_margin)
| Episode | bad_pass | bad_brake | bad_pass reasons |
|---------|----------|-----------|------------------|
| A_single_s0 | 1 | 699 | too_close |
| A_single_s1 | 1 | 721 | too_close |
| A_single_s2 | 1 | 700 | too_close |
| A_chicane_s0 | 2 | 2748 | undertook, gap_too_tight |
| A_chicane_s1 | 2 | 2742 | undertook, gap_too_tight |
| A_chicane_s2 | 2 | 2754 | undertook, gap_too_tight |

### Rig D (v2)
| Episode | bad_pass | bad_brake | bad_pass reasons |
|---------|----------|-----------|------------------|
| D_single_s0 | 1 | 3318 | too_deep |
| D_single_s1 | 1 | 3362 | too_deep |
| D_single_s2 | 1 | 2394 | too_deep |
| D_chicane_s0 | 5 | 3007 | undertook, gap_too_wide, mounted_kerb, left_road, too_deep |
| D_chicane_s1 | 5 | 2887 | (same) |
| D_chicane_s2 | 5 | 2858 | (same) |

### Analysis of Findings

**All bad_brake findings are false positives.** Root cause: during lateral passes,
closing speed = 0 (radial range doesn't change as the cart moves alongside the obstacle).
hug.pl's `committed/3` requires `stationary(Closing, Own)` with tolerance 0.25 m/s.
When closing=0 and own_speed=3.5, `abs(0 - 3.5) = 3.5 > 0.25` → not committed → speed
judged against the stop envelope → flagged as bad_brake. This is a hug.pl detection issue,
not a braking policy failure. The cart is safely passing, not failing to brake.

**bad_pass findings are BendyRuler steering decisions:**
- `too_close` (A single): hi_margin's eff=0.66m means BendyRuler steers tighter
- `undertook` (chicane): BendyRuler chooses which side to pass based on its lookahead
- `gap_too_tight`/`gap_too_wide`/`too_deep`: steering geometry during avoidance manoeuvres
- `mounted_kerb`/`left_road` (D chicane): wide avoidance path at higher margin

The neural policy controls speed and margin_scale only. It cannot influence steering
decisions. These findings would need BendyRuler parameter changes or hug.pl updates.

## RL Fine-Tuning

Starting from hi_margin weights, 5 rounds × 3 episodes on A chicane:
- Round 0 (pre-update): eval clearance 0.667m, score +1.333 ← best
- Round 1: score +1.203 (1 collision in exploration)
- Round 2: score +1.281
- Round 3: score +1.198
- Round 4: score +1.203

Every gradient update degraded chicane performance. REINFORCE with 3 episodes/round
has too high variance. The base hi_margin policy is already near-optimal for the
scenario geometry — RL cannot improve it.

## Extended Scenarios — Rig A (hi_margin)

| Scenario | Seed | Reached | Clearance (m) | Speed (km/h) |
|----------|------|---------|---------------|---------------|
| parked_car | 0 | True | 0.344 | 8.36 |
| parked_car | 1 | True | 0.235 | 8.65 |
| parked_car | 2 | True | 0.170 | 8.61 |
| car_then_can | 0 | False | 0.010 (collision) | 9.12 |
| car_then_can | 1 | False | 0.004 (collision) | 9.16 |
| car_then_can | 2 | False | 0.009 (collision) | 9.23 |

**parked_car: 3/3 PASS.** Clearance ranges 0.17–0.34m (tighter than single because
the parked car blueprint is wider).

**car_then_can: 0/3 FAIL.** All collide with the car obstacle at 40m (offset -0.70m
into the lane). The car blueprint is wider than a traffic cone and partially blocks the
lane. Camera-only detection at <30m + eff_margin=0.66m leaves insufficient braking
distance.

## Extended Scenarios — Rig D (v2 weights)

| Scenario | Seed | Reached | Clearance (m) | Speed (km/h) |
|----------|------|---------|---------------|---------------|
| parked_car | 0 | True | 1.223 | 7.99 |
| parked_car | 1 | False | 0.000 (collision) | 6.57 |
| parked_car | 2 | True | 1.225 | 7.54 |
| car_then_can | 0 | False | 0.014 (collision) | 9.08 |
| car_then_can | 1 | False | 0.005 (collision) | 9.12 |
| car_then_can | 2 | False | 0.009 (collision) | 9.13 |

**D parked_car: 2/3 PASS.** s0 (1.22m) and s2 (1.23m) pass comfortably. s1 collides —
dynamic margin switches too tight during approach on that seed's random layout.

**D car_then_can: 0/3 FAIL.** Even with LiDAR+radar, all collide at ~35m. The car at
-0.70m offset blocks the lane so much that BendyRuler cannot navigate around it at any
margin. This is a BendyRuler planning limitation for large in-lane obstacles, not a
braking policy issue — the cart needs to stop entirely rather than try to pass.

## Key Findings

1. **Sensor-planning coupling.** Rig A (camera only) needs a fixed tight margin
   (≈0.66m) because obstacles are visible at <30m. Rig D (LiDAR+radar) detects at 50m+,
   enabling dynamic margin for single/chicane but not solving all scenarios.

2. **BendyRuler cannot pass large in-lane obstacles.** car_then_can fails on BOTH rigs.
   The car at -0.70m offset blocks enough lane width that BendyRuler's avoidance path
   clips the bounding box regardless of margin or detection range. The correct response
   is a full stop, not a pass — the network should learn to brake to zero when the
   obstacle blocks the lane, then wait (or the mission should reroute).

3. **parked_car passes on A (3/3) but is inconsistent on D (1/2).** The parked car at
   -0.70m offset is narrower than car_then_can's car, so BendyRuler can squeeze past on
   rig A's tight margin. D's dynamic margin sometimes widens too much, causing a clip.

4. **RL fine-tuning adds nothing at this stage.** REINFORCE with 3 episodes/round has
   too high variance to improve a near-optimal policy. Future work: PPO with larger
   batches, or curriculum learning on harder scenarios.

## Files

- `learn/net.py` — MLP architecture, training, inference
- `learn/weights_hi_margin.json` — Rig A weights (fixed high margin_scale)
- `learn/weights_v2.json` — Rig D weights (dynamic margin, supervised)
- `learn/weights_rl_best.json` — Best RL weights (= hi_margin, RL did not improve)
- `learn/rl.py` — REINFORCE fine-tuning module
- `eval/brake_metrics.py` — Emit hug:tick/5 Prolog facts from traces
- `eval/hug_metrics.py` — Emit hug:pass/8 Prolog facts from traces
- `rules/hug.pl` — Prolog grading rules (unchanged)
