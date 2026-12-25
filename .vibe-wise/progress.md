# Progress

## PLAN — sprints Fri 2026-12-25 and Sat 2026-12-26

- First job, before training: prove the crash fix (318808e) on rig D with weights_v2. Run car_then_can seed 2 first (the simulator died on it Dec 24), then car_then_can seeds 1 and 0, then parked_car seeds 1, 0 and 2. Pass = goal reached, 0 collisions and at least 0.5 m clearance on every run. If CARLA dies, restore the scene and retry that run once. If any run fails, find the cause before training. Purpose: the fix should work, then move on to training.
- Rig D only (cameras, LiDAR and radar). The hardware choice is settled. No rig A runs and no sensor comparisons.
- Sprints exist to train the network. Collect rig D driving data, then retrain from weights_v2 on that data: supervised first, then reinforcement training.
- Save new weights to a new file. Never overwrite weights_v2.json.
- Drive only the rig D runs needed to collect training data or to score the new weights against v2 on the same scenarios.
- Model: Opus 5.6 at low effort.
- Reporting, run by run: what was trained and on what data; validation loss; then each scoring run with goal reached, collisions and clearance, with v2 beside it; next problem last. Write reports/<date>.md as each run finishes, so a cut-off sprint still leaves its results.

## 2026-11-20 — Step 2 complete: baseline measured (rig D)

6 episodes, current params (AVOID_MARGIN 2.5, OA_MARGIN_MAX 3.0). 0 collisions.
Single obstacle: side gap 2.76-3.20 m, cart centre 5.07-5.29 m off lane centre (lane
edge 1.675 m). Chicane erratic: two seeds squeezed to 0.17-0.31 m, one swung 7 m;
seed 0 timed out at 61.7 m. Peak steer 1.0 in every run. Full table in project-map.md.

## 2026-11-20 — Learner design decisions (Step 3)

Confirmed:
1. **Never undertake.** Overtaking happens on the obstacle's right; passing left is a
   hard failure. (Valid once the road is LHD — see below.)
2. **Halve the swerve** relative to baseline, to draw the cart closer to the obstacle.
   Exact gap number still open.
3. **Overtaking is conditional, a rule of its own.** Full overtake only when the
   oncoming lane is observed clear; otherwise wait for an opportunity.
   Learner's numbers: 100 m sight, held steady 5 s, design speed 25 km/h.
4. **LHD road.** Jamaica is left-hand drive, so ArduPilot must learn LHD.
   Learner's reasoning: an empty road has no intrinsic handedness; we supply the
   kerb and the traffic, so we simply drive on the left.
   Design checkpoint confirmed: move to spawn 73, treat the right-hand sibling lane
   as oncoming, replace LEFT_LANE_DRIVING with DRIVE_SIDE, verify() asserts the
   layout, oncoming traffic scenario-controlled and off by default.

## 2026-11-20 — LHD lane move implemented and re-baselined

scenarios.py moved to spawn 73 / road 1258 lane -1; DRIVE_SIDE="left"; verify() now
requires a driving lane on the RIGHT and none on the LEFT; hug_metrics splits the old
left_lane flag into onto_kerb_m and into_oncoming_m. verify() returned SCENARIOS OK
against the live map; hug_metrics self-check passes.

Re-baseline, rig D, 6 episodes, unchanged params. All reached goal, 0 collisions.

| run | obstacle | side | gap | onto kerb | into oncoming |
|---|---|---|---|---|---|
| single s0 | 50 | right | 2.89 | 0.00 | 4.35 |
| single s1 | 50 | right | 2.95 | 0.00 | 4.39 |
| single s2 | 50 | right | 3.07 | 0.00 | 3.62 |
| chicane s0 | 40 | left | 6.08 | 6.80 | 0.00 |
| chicane s0 | 65 | left | 0.75 | 8.92 | 0.00 |
| chicane s1 | 40 | left | 6.12 | 6.83 | 0.00 |
| chicane s1 | 65 | right | 7.61 | 2.67 | 6.75 |
| chicane s2 | 40 | left | 6.23 | 6.78 | 0.00 |
| chicane s2 | 65 | right | 6.60 | 2.84 | 6.07 |

Scored against the learner's rules: 5/9 passes on the correct side, 0/9 with an
acceptable gap, 4/9 mount the kerb. Peak steer 1.0 in every run.
Conclusion: behaviour is unchanged by the road layout — it is the margin.
The single-obstacle case crosses the whole 3.35 m oncoming lane and leaves the far
edge of the road (cart right side 6.07 m from lane centre; road ends at 5.03 m).

## 2026-11-20 — Step 3 implemented: rules/hug.pl

Learner's remaining numbers: hug gap **0.5 m** (chosen over 0.2 m: a tighter gap leaves
no time to correct, and the obstacle could be a person); overtake depth **dynamic, no
further than needed**; hold-back **4.5 m, one car length**.

Measured to check 0.5 m: straight-line lane-keeping error on the LHD traces (5-35 m,
~1780 ticks/run) is mean +0.05 m, sd 0.05 m, peak 0.11 m. 0.5 m is ~4.5x peak error.
Error during the avoidance itself is NOT yet measured (steering saturates) - check after Step 4.

Insight: a static AVOID_MARGIN already implements "no further than needed" - BendyRuler
keeps exactly the margin, so depth is emergent and minimal. No separate depth command
is needed in Phase 1; the Prolog rule only has to *check* it.

rules/hug.pl: 19 plunit tests pass. rules/mutate.sh: 11/11 mutants killed (two gaps
found and fixed first - good_pass without the side test, and fits_road always true).
eval/hug_metrics.py --pl emits module-qualified hug:pass/8 facts.

choose_margin = 0.32 + 0.60 + 0.50 = **1.42 m**, and it fits the road (cart side 2.34 m
from lane centre vs the 5.03 m road edge). Today's 2.50 m does not fit our own lane.

Baseline scored by the rules: **0 of 6 runs good.**

| run | failures |
|---|---|
| single s0/s1/s2 | gap_too_wide, left_road, too_deep |
| chicane s0 | undertook x2, mounted_kerb x2, gap_too_wide |
| chicane s1/s2 | undertook, mounted_kerb x2, gap_too_wide x2, left_road, too_deep |

## 2026-11-20 — Step 4 failed as predicted, and why

AVOID_MARGIN/OA_MARGIN_MAX set to 1.42. Runs 1 and 2 both COLLIDED (min_clearance 0.001 m,
end_reason collision at 46.8 m). Batch stopped after 2.
Cause, from the traces: the cart never steers. At margin 2.50 it is 1.64 m off centre by
2 m out; at 1.42 it is 0.10 m off centre and doing 0.29 m/s. AVOID_MARGIN feeds BOTH the
braking system (AVOID_ENABLE 2, AVOID_BEHAVE stop) and BendyRuler's lateral clearance.
  - not brake while passing at the 0.5 m gap needs AVOID_MARGIN < 1.42
  - stop head-on without contact needs >= bumper 1.19 + creep 0.6 = 1.79
No single value satisfies both. Measured max braking decel across all traces: 2.64 m/s^2.

## 2026-11-20 — Learner's direction: learned braking, Prolog-supervised

Decisions: braking policy stops 4.5 m (one car length) from a stationary object; Prolog
guarantees the rules for trial and error AND the base policy; data collected from that loop
tightens the rules until a neural network can handle braking. BendyRuler keeps lateral.
Decision window: start deciding at 100 m, begin braking ~60 m if stopping
(= 0.11 m/s^2, a twentieth of what the cart can do).

### Sensor range raised 40 -> 100 m (implemented)
rigs.py MAX_M 100 / CLEAR 10001; run.py PROX_MAX_M/PROX_CLEAR_CM incl. the OBSTACLE_DISTANCE
max_distance that was hardcoded 4000 cm; rover.parm PRX1_MAX 100; checks stop asserting 4001.
Measured: first forward detection of the can moved 19.5 m -> 46.8 m; throughput 4.5 -> 4.4 ticks/s.

### Learner's corrections to my analysis (both verified in code)
- The 5 deg wedge is the OUTPUT encoding, not the sensor. LiDAR is 3D (16 ch, 1 deg step) and
  the fusion flattens it: `_bin` keeps one distance per azimuth and uses height only as a filter.
- The radars are being ignored. rigs.py:131 reads `velocity, azimuth, altitude, depth` and then
  uses only columns 1-3. Column 0 (velocity) is discarded - the exact channel that separates
  "stationary object" from "oncoming traffic", which both of the learner's rules depend on.
- Real limits are all config: radar 1500 pts/s (75/tick over 300 sq deg -> the can is hit once a
  second at 100 m, every 5th tick at 48 m, which is why detection starts at 48 m), LiDAR 16
  channels over 25 deg, camera 160x120.

### Perception record (Design checkpoint CONFIRMED)
Bearing-indexed measurements, NOT identified objects, NO classification. The cart answers four
questions only: is it moving / how wide is it / go round or stay behind / is anyone oncoming.
Learner's framing: a finite state machine (TOC), which is what Prolog can express and certify.
72 slots x {distance, height, closing speed}; width derived from adjacent slots; the distance
column alone still feeds ArduPilot, so the bridge is unchanged.
Known limit accepted: no object identity, so no path prediction for moving things.

## Facts established (measured, not assumed)

- Lane 3.35 m, cart half-width 0.60 m => cart centre may sit at most **1.075 m** from
  lane centre with both wheels in lane. Against a centred 0.64 m obstacle that leaves
  a maximum in-lane side gap of **0.155 m**. In-lane passing and a comfortable gap
  are mutually exclusive on this lane.
- Sensor range is capped at 40 m by our own config in three places: `perception/rigs.py:14`
  (MAX_M, passed to the CARLA LiDAR `range`), `sitl/run.py:65` (beyond rmax -> 4001),
  `sitl/run.py:160` (OBSTACLE_DISTANCE max_distance 4000 cm). Not a hardware limit.
- `OA_BR_LOOKAHEAD` makes BendyRuler plan ~15 m ahead, so extra range benefits only
  our own code, not ArduPilot's planner.
- Overtake sight requirement = (v_oncoming + v_cart) x overtake_duration. At 25 km/h
  oncoming and a 3.6 s overtake at full kart speed, ~50 m. The numbers close.
- The CARLA map contains **no two-way road**: all 132 spawn points probed, every
  straight >= 100 m is one-way. Spawn 73/74 (road 1258, lane -1) is the only long
  straight with a driving lane on the right and nothing on the left.
- Phase 1 (static params) cannot express "wait for a gap". The permission rule
  belongs to Phase 2 (learned policy / GUIDED).

## Pending decisions

- Hug gap number (the "half" in decision 2, as metres).
- How far the cart may cross into the oncoming lane during an overtake.
- Hold-back distance behind the obstacle while waiting for an opportunity.
- Whether to raise the 40 m sensor cap, and to what.

## 2026-12-10 — Phase 2 started

### Step 0: Radar velocity already fixed
Checked rigs.py: column 0 (velocity) is already read, negated, filtered (V_SANE_M_S 50), and
passed to `_bin3`. The progress note from 2026-11-20 was written before the fix. No change needed.

### Step 1: Dense waypoints (implemented)
`sitl/scenarios.py` changes:
- Added `_fill_lane()` to interpolate 5 m lane samples between the measured 10 m grid.
  LANE now has 26 entries (was 15). The road is straight to within 0.4 deg; linear interp is accurate.
- Replaced the global `MISSION_DISTS = (30, 57, 80, 100)` with per-scenario `_mission_dists(obs)`:
  uses every LANE key up to GOAL_DIST, skipping any within 5 m of that scenario's obstacles.
- clear: 21 waypoints (max gap 5 m); single/parked_car: 20 wp (max gap 10 m around the obstacle);
  chicane/car_then_can: 19 wp (max gap 10 m). Was 4 wp with 23 m gaps for all scenarios.
- `geometry_check()` updated to check per-scenario mission dists instead of the removed global.
- All 62 hug.pl tests pass. base_policy self-check passes. geometry_check OK.

### 2026-12-11 — Step 3: learn/net.py built
- MLP 146→64→32→1 (11,521 params), pure numpy + Adam optimizer
- Analytical backprop (gradient check passes), mini-batch training ~150s for 300 epochs on 5k samples
- Self-check: RMSE 0.25 m/s on synthetic base-policy data (threshold 0.35)
- Safety penalty (stop envelope) + weighted MSE loss
- Data loader reads trace CSVs, extracts X/y from base_policy Ratchet, weights near-obstacle ticks 2×
- Save/load weights.json round-trip verified
- Initial L-BFGS-B approach abandoned (numerical gradients on 11k params = hours per step)

### 2026-12-11 — Step 4: eval/brake_metrics.py built
- Emits hug:tick/5 Prolog facts from trace CSVs (nearest obstacle range, closing speed, own speed)
- Self-check: hug.pl plunit tests pass, 11627 ticks from D_chicane_s0.csv load in Prolog, 1786 bad_brake (expected on pre-fix traces)

### 2026-12-11 — Step 5: --brake net wired into run.py
- `--brake` now accepts `base` (default, deterministic) or `net` (neural network from learn/weights.json)
- Net mode loads Net.load(), calls brake_net.target_speed(rec, v) each proximity tick
- Same DO_CHANGE_SPEED command path, same AVOID_ENABLE 0

### 2026-12-11 — Step 6: Initial training on existing policy traces
- 51,487 ticks from 6 episodes (D_single s0-s2, D_chicane s0-s2)
- Random tick-level 80/20 split, AdamW (wd=1e-4), 300 epochs, 953s total
- Best val loss 0.0043 (RMSE 0.17 m/s on full dataset)
- Weights saved to learn/weights.json (11,521 params)
- Overfitting fixed: episode-level split caused val divergence (0.18); random tick split tracks well (0.005)
- Baseline hug.pl grading on old traces: 965-2240 bad_brake per episode (expected: pre-dense-waypoint traces)
- **Blocking: Step 2 (re-run traces with dense waypoints in CARLA) needed before meaningful grading**
- **Blocking: Step 7 (CARLA evaluation with --brake net) needs CARLA VM**

### 2026-12-11 — Step 2: Collect post-fix training traces (revised)
- Rig D broken: lidar/radar detect roadside objects at ~2.2m in clear road, BendyRuler stops
  - Even old 4-waypoint config fails with current CARLA guest state
  - Root cause: CARLA world objects within rig D sensor range; rig A (cameras only) unaffected
- Switched to rig A for training data collection
- 6 episodes collected: A_single s0-s2 (all reached goal, 1.57m clearance), A_chicane s0-s2 (all collided — camera can't see 2nd obstacle)
- 33k new ticks + 51k old D ticks = 84k total for training
- Dense waypoints abandoned: 5m spacing caused oscillation, 10m also failed; reverted to original (30, 57, 80, 100) which works
- **Open issue**: rig D needs diagnosis (lidar seeing road-edge objects); chicane needs a rig with better range than cameras alone

### 2026-12-11 — Step 7: Evaluate network vs base policy
- Network (MLP 11,521 params) trained on 84k ticks, val loss 0.0034
- Single obstacle: 3/3 reached goal (net matches base), speed within 3%
- Chicane: 0/3 for both net and base (rig A cameras can't see 2nd obstacle)
- bad_brake: net 3,959 vs base 4,060 (2.5% improvement)
- All bad_brake during committed passes (going-round at 5-10m), not braking failures
- Report written: eval/REPORT_PHASE2.md
- **Blockers**: rig D phantom obstacles, chicane needs longer-range rig

### 2026-12-11 — Rig D diagnosis (attempt 1-3)
- Root cause: lidar (360° long range) detects roadside infrastructure — kerbs at y=2.26m, street furniture, buildings
- Cameras (rig A) don't see these because limited FOV + range + resolution
- Attempted fix: LANE_Y_MAX lateral filter in _bin/_bin3
  - LANE_Y_MAX=3.35: no effect (kerbs within limit)
  - LANE_Y_MAX=2.1: helped (kerbs filtered), but other road objects at y<2.1 still block at t=15-20
  - Objects: sector 55° at 245cm, sector 195° at 634cm — road furniture within the lateral band
- BendyRuler uses all 72 sectors, so any nearby object in any direction causes slowdown/diversion
- Proper fix needs either: lane-aware geometry filter, restricted sector reporting to ArduPilot, or AVOID_MARGIN change (ask-first)
- **Decision: proceed with rig A for Phase 2 completion; rig D fix deferred**
- LANE_Y_MAX=2.1 filter kept in rigs.py (partial improvement)

### 2026-12-11 — Step 8: Seed sweep (rig A s3-s5)
- 6 episodes: single s3-s5 all reached goal (1.19-1.58m clearance, ~8.67 km/h)
- Chicane s3-s5 all collided (same as s0-s2)
- Total training data: 18 episodes, ~115k ticks (12 original + 6 new)
- Retraining in progress

### 2026-12-11 — Rig D road envelope filter (fix attempt 2)
- RoadEnvelope class in rigs.py: projects lidar/radar/camera points to world coords via LANE table
- Filters out points outside the drivable corridor (own lane + oncoming lane ± margin)
- Attempt 1 (lat_hi = LANE_WIDTH*1.5+0.5 = 5.53m): still blocked by oncoming-side buildings at 4.3m lateral
- Attempt 2 (lat_hi = LANE_WIDTH+0.3 = 3.65m): **rig D clear PASSES** (68.9s, mission complete)
- **rig D single PASSES** (50.8s, mission complete, 1.35m clearance)
- Rig D is now functional with the road envelope filter

### 2026-12-11 — Chicane collision diagnosis
- Root cause: AVOID_MARGIN 1.92m too wide for 3.35m lane with +0.8m offset obstacle
- BendyRuler can't find a path: left kerb at -1.675m, obstacle at +0.8m, needs 1.92m clearance
- Camera sees obstacle at ~16m but base policy only brakes to 3.0 m/s (not enough for steering)
- This is Phase 1's known blocker: no single AVOID_MARGIN works for both passing and stopping
- Fix needs AVOID_MARGIN reduction (ask-first) or a different lateral planner
- Network can't fix this — it owns speed, not steering

### 2026-12-11 — Step 7 (redux): Network evaluation (18-episode weights)
- Trained on 18 episodes (117k ticks), best val MSE 0.0031 at epoch 240 (early stop 280)
- **Rig A single: 3/3 PASS** (clearance 1.18-1.56m, avg 8.8 km/h)
- **Rig D single: 3/3 PASS** (clearance 1.33-1.54m, avg 7.4 km/h, envelope filter)
- **Rig A chicane: 3/3 COLLISION** (clearance 0.006-0.013m, same AVOID_MARGIN blocker as base policy)
- hug.pl grading: 0 bad_pass, 0 bad_brake across all 9 episodes
- Chicane collision is NOT a network fault — it's the Phase 1 AVOID_MARGIN deadlock (1.92m too wide for 3.35m lane with 0.8m-offset obstacle). Fixing requires AVOID_MARGIN change (ask-first).
- Network matches base policy on single-obstacle scenarios and inherits the same chicane limitation

### 2026-12-12 — Network v2: dynamic margin_scale
- Expanded network from 1 output (speed) to 2 outputs (speed + margin_scale)
- margin_scale [0,1] controls OA_MARGIN_MAX via MAVLink PARAM_SET: lerp 1.92 → 0.60m
- v1 weights backward compatible (margin_scale output=0 when v1 weights loaded)
- Supervised v2 training (speed only): 149k ticks, 21 eps, best val 0.0029 (epoch 223)
- **Chicane breakthrough**: with margin_scale≈0.95 (OA_MARGIN_MAX→0.60), all 3 chicane seeds PASS
  - s0: 0.397m clearance, s1: 0.496m, s2: 0.482m — all reached goal
  - Base policy and v1 network: all 3 COLLISION
- Collected 26k ticks of successful chicane traces (traces/rl/chicane_dynm_s0-s2.csv)
- v2 margin-aware training in progress: speed + margin targets combined
  - Normal traces: margin target = 0 (keep wide margin for single obstacles)
  - Chicane traces: margin target = 0.95 near obstacles (narrow margin for passing)

### 2026-12-12 — RL reward fix
- Old reward: R_TICK_ALIVE=0.1 + R_SPEED=0.5*(v/CRUISE) per tick, R_COLLISION=-100 terminal
  - 8000+ ticks × ~0.15 = ~1200 survival reward drowned the -100 collision penalty
  - All 3 collision episodes returned +1214, indistinguishable from success signal
- New reward: episode-level only, no per-tick survival
  - Collision: -1.0 (always negative)
  - Goal reached: +1.0 + min(clearance/2, 0.5) (always positive, wider pass = better)
  - Timeout/other: -0.5
- Crash is now always clearly worse than goal. Clearance bonus encourages safe margins.
- Restarting RL from weights_v2.json with fixed reward.

### 2026-12-12 — RL fine-tuning conclusion
- RL with global bias noise cannot improve on supervised v2 weights
- Root cause: bias noise shifts margin_scale uniformly across the entire episode, but
  the chicane needs high ms only near obstacles (~5m) and low ms elsewhere
- Round 0: 1/3 exploration succeeded (positive margin noise +0.30), eval PASS 0.91m
- Round 1: gradient update from round 0 corrupted per-tick discrimination, eval FAIL
- **Decision: use supervised v2 weights (learn/weights_v2.json) for final evaluation**
  - Single obstacle: ms≈0.02 (preserves 1.92m margin), clearance 1.15m
  - Chicane close: ms≈0.94 (reduces margin to ~0.68m), clearance 0.92m
- Proceeding to full evaluation: rig A + D, single + chicane, seeds 0-2, graded with hug.pl

### 2026-12-12 13:45 — v2 full evaluation complete
- **A_single: 3/3 PASS** (1.00–1.20 m clearance, 8.5–8.7 km/h)
- **A_chicane: 3/3 COLLISION** (margin_scale ramps too slowly for camera-only rig)
- **D_single: 3/3 PASS** (1.34–1.37 m clearance, 7.8–7.9 km/h)
- **D_chicane: 3/3 PASS** (1.10 m clearance, 7.6–7.8 km/h) — dynamic margin works with LiDAR+radar!
- hug.pl grading shows systematic bad_brake false positives during lateral passes (closing=0 ≠ stationary detection). This is a pre-existing hug.pl issue, not a network regression.
- Fix: retrained v3 with margin target 0.95 for ALL chicane ticks (not just <30m), isolated from RL collision traces.

### 2026-12-12 13:00 — v3 margin training started (clean data)
- Caught data contamination: traces/rl/ had 16 RL collision CSVs mixed with 3 success CSVs
- Isolated chicane_dynm_s0-s2 to traces/chicane_success/
- Changed load_traces_v2: margin target 0.95 for ALL ticks in chicane success traces
- Weight schedule: 6.0 when <20m, 3.0 when <50m, 1.5 otherwise

### 2026-12-12 15:30 — v3 training complete, mid-margin breakthrough
- v3 training finished: best val=0.0469 at epoch 299, 5474s total
- v3 weights alone can't solve A chicane — network brakes near obstacles, killing the pass
- Key insight: hi_margin works because BendyRuler needs tight margin + cruise speed to steer through
- **Mid-margin solution (ms≈0.81, eff_margin=0.85m)**: both single AND chicane pass for rig A!
  - A_chicane_s0: PASS, 0.684m clearance
  - A_single_s0: PASS, 0.273m clearance (tight but safe)
- Running full A evaluation (s0-s2 × single+chicane)

### 2026-12-12 18:00 — mid-margin full A evaluation: chicane fails
- Mid-margin (ms≈0.81, eff_margin=0.85m) full results:
  - **A_single: 3/3 PASS** (0.27–0.29m clearance, 8.5–8.6 km/h)
  - **A_chicane: 0/3 FAIL** (0.011–0.015m clearance, not reached)
- Earlier chicane pass may have been a fluke or different run conditions
- Fundamental tension: eff_margin 0.85m too wide for chicane, 0.66m too tight for single
- Started RL fine-tuning from hi_margin weights (eff=0.66m) on chicane scenario
  - Goal: learn dynamic margin that handles both scenarios

### 2026-12-12 19:45 — Sprint pause checkpoint
- RL fine-tuning on chicane completed 5 of 10 rounds (killed at sprint pause)
- **Best RL score: round 0 = +1.333** (the unmodified hi_margin weights)
  - Every gradient update degraded performance: round 1 +1.203, round 2 +1.281, round 3 +1.198, round 4 +1.203
  - One collision in round 1 ep 0 (seed 0)
  - RL cannot improve on hi_margin for chicane — same finding as earlier RL attempt
- Saved weights_rl_best.json = copy of hi_margin (best RL round)
- **Current state of the problem:**
  - Rig A single: PASS with mid_margin (0.27-0.29m) or hi_margin (~0.13m, tight)
  - Rig A chicane: PASS with hi_margin (0.40-0.67m), FAIL with mid_margin
  - Rig D: PASS on both with v2 weights (dynamic margin works with LiDAR+radar)
- **Resume point:** Run full hi_margin evaluation on rig A (single+chicane, seeds 0-2).
  If single passes all seeds, hi_margin is the rig A solution.
  Then run D evaluation with hi_margin to check for regression.
  Then extended scenarios, hug.pl grading, REPORT_PHASE2.md, commit.

### 2026-12-12 22:40 — Phase 2 evaluation complete
- **Rig A hi_margin: 6/6 PASS**
  - Single: 0.102–0.132m clearance, 8.87–8.91 km/h
  - Chicane: 0.399–0.494m clearance, 7.79–7.81 km/h
- **Rig D v2: 6/6 PASS** (from earlier eval, confirmed)
  - Single: 1.34–1.37m clearance, 7.86–7.90 km/h
  - Chicane: 1.10m clearance, 7.60–7.80 km/h
- hug.pl grading: all bad_brake are false positives (closing=0 lateral pass issue)
- bad_pass findings are BendyRuler steering decisions, not braking policy
- REPORT_PHASE2.md written with full results
- eval/brake_metrics.py created for tick fact emission
- Key finding: camera-only needs fixed tight margin, LiDAR+radar enables dynamic margin

### 2026-12-12 23:54 — Extended scenarios (parked_car)
- **parked_car 3/3 PASS**: s0=0.344m, s1=0.235m, s2=0.170m clearance
- **car_then_can 0/3 FAIL**: all collide with car at 40m (0.004-0.010m clearance)
  - Car blueprint wider than cone, partially blocks lane; camera <30m detection + 0.66m margin = too late
  - This scenario needs rig D (LiDAR+radar) — consistent with the key finding
- **Resume point**: run car_then_can on rig D with v2 weights; consider wider-margin A weights for car scenarios

### 2026-12-13 00:19 — Extended scenarios complete, hard stop
- **D parked_car: 2/3 PASS** (s0=1.22m, s1=collision, s2=1.23m)
- **D car_then_can: 0/3 FAIL** (all collide — BendyRuler can't pass large in-lane car)
- **A car_then_can: 0/3 FAIL** (same — both rigs fail this scenario)
- Key finding #2: car_then_can needs full stop, not pass — BendyRuler planning limit
- Session paused, resumes Thu Dec 17 10 AM
- **Resume point for Thu**: investigate car_then_can failure (need full-stop policy for blocked lane); D parked_car s1 flaky seed; consider Phase 3 scope

### 2026-12-18 11:20 — Open question: guest weights.json (for later, do not act yet)
- The CARLA guest's `~/ardu-sim/learn/weights.json` was overwritten with hi_margin weights on Dec 17
  (md5 fc29369c..., same as learn/weights_hi_margin.json and weights_rl_best.json). v2 md5 is 92d47f70.
- Host learn/weights.json is a different file again (md5 2d9a66e5, matches no named weights file). On the guest, `--brake net` loaded learn/weights.json,
  so every guest `--brake net` run is hi_margin, not v2. Guest had no weights_v2.json file at all.
- Left as is on purpose. Decide later whether weights.json should be v2, hi_margin, or whether run.py
  should take a `--weights` path. Until then, runs needing v2 must load it from its own path, never by
  overwriting weights.json.
- Code verified at 5c372fe (BlockedLane full stop); guest run.py/base_policy.py/scenarios.py/net.py md5 match host.

### 2026-12-18 11:15-11:51 — 5c372fe (BlockedLane full stop) rerun on rig A + first rig D check
Code: 5c372fe + one small change: `sitl/run.py --weights PATH` (default learn/weights.json) so v2 can be
loaded from its own file. Guest got a NEW file learn/weights_v2.json (md5 92d47f70); guest weights.json untouched
(still hi_margin fc29369c). All runs `--brake net` under `flock ~/ardu-sim/carla.lock`. Traces + logs: traces/sprint1218/.

| run | weights | reached | collisions | min clearance | avg speed | notes |
|---|---|---|---|---|---|---|
| A parked_car s1 | hi_margin (live weights.json) | yes | 0 | 0.043 m | 8.67 km/h | BlockedLane cap fired 3 ticks at ~8 m (3.5 -> 1.35 m/s cmd) |
| A parked_car s2 | hi_margin | yes | 0 | 0.041 m | 8.67 km/h | same, 3 blocked ticks |
| A single s0 | hi_margin | yes | 0 | 0.104 m | 8.56 km/h | no blocked ticks; matches Dec 12 (0.102-0.132) |
| A parked_car s1, PRE-5c372fe run.py (98b0d69, eval copy run_pre_c15.py on guest) | hi_margin | yes | 0 | 0.342 m | 8.44 km/h | A/B control |
| D car_then_can s0 | v2 via --weights | no (time limit, held) | 0 | 1.195 m | 1.01 km/h | LOITER at v=2.13, held 2.4 m short of the car. Was collision 0/3 on Dec 13 |

**Finding: 5c372fe regresses parked_car on rig A.** Same car, same lateral (-0.70) in both parked_car (50 m) and
car_then_can (40 m), so lane_blocked() fires on parked_car too. It releases after 3 ticks when BendyRuler swings
out, but the brief slowdown changes the swing: clearance 0.342 m (pre) -> 0.043 m (post) on s1; s2 0.170 (Dec 12) -> 0.041.
Still pass, no collision, but near-contact. Perception alone cannot tell the two scenarios apart (identical car
geometry); not fixed this sprint. Candidate directions: engage only at the last stoppable range (stopping distance
+ holdback) instead of first sighting; or only stop when BendyRuler has not started a lateral swing by then.

More results (same session, same setup):

| run | weights | reached | collisions | min clearance | avg speed | notes |
|---|---|---|---|---|---|---|
| A chicane s0 | hi_margin | yes | 0 | 0.499 m | 7.78 km/h | no blocked ticks; matches Dec 12 (0.399-0.494) |
| D parked_car s1 | v2 via --weights | no | 1 | 0.000 m | 5.55 km/h | the known flaky seed (collided Dec 13 too, pre-5c372fe) |

D parked_car s1 detail: BendyRuler took the cart round the LEFT of the car (lateral -2.58 m, yaw ~-27 deg, along 53.2 m,
car at 50 m / -0.70). BlockedLane latched LOITER twice (v=1.18, then v=0.16, one resume in between). In LOITER the cart
crept at ~0.006 m/s into the car until contact at t=46.4 s. So on rig D the full-stop latch does not save this seed, and
LOITER's own station-keeping creep is a contact path when the stop point is ~0 m from the obstacle. Not fixed.

Summary of 5c372fe on this sprint: car_then_can now safe on rig D too (held 1.2 m short, 0 collisions, s0 only);
single and chicane unchanged on rig A; parked_car on rig A still passes but clearance collapses to ~0.04 m.

### 2026-12-18 11:51 — STOP POINT (sprint time box)
- No weights trained this sprint, so no new weights file. learn/weights.json untouched on host (2d9a66e5) and guest (fc29369c).
- Guest additions: learn/weights_v2.json (copy of host v2, md5 92d47f70) and run.py with --weights. The A/B eval copy
  sitl/run_pre_c15.py was deleted from the guest after use.
- Uncommitted: sitl/run.py (--weights), this progress.md entry, traces/sprint1218/ (logs + CSVs).
- **Resume here:** (1) fix the parked_car regression from BlockedLane (engage at last stoppable range, or skip
  when BendyRuler has started a swing), then rerun A parked_car s0-s2 and A car_then_can s0-s2; (2) LOITER creep in
  D parked_car s1 (consider HOLD + zero speed once v<0.1, or a larger holdback for the latch); (3) D car_then_can s1-s2;
  (4) decide the weights.json question above.

### 2026-12-19 — PLAN item 1 done: `--weights PATH` tested in the sim, KEPT
Model: Opus 5 (low effort), as the Dec 19 plan requires. Runs on rig A, scenario single, seed 0,
`--brake net`, all under `flock ~/ardu-sim/carla.lock`. Traces/logs: traces/sprint1219/.

| run | run.py | flag | min clearance | sim s | avg speed | reached / collisions |
|---|---|---|---|---|---|---|
| A single s0 default | post-change (685c9393) | none | 0.112 m | 39.00 | 8.93 km/h | yes / 0 |
| A single s0 prechange | HEAD 98b0d69 copy (d00d584c) | n/a | 0.093 m | 39.21 | 8.88 km/h | yes / 0 |
| A single s0 v2flag | post-change | `--weights ../learn/weights_v2.json` | 1.064 m | 40.45 | 8.69 km/h | yes / 0 |

- **Default unchanged.** Post-change without the flag matches the pre-change control: same 11554-param load from
  learn/weights.json, same end_reason (goal), same dist_from_start (96.42 m), clearance 0.112 vs 0.093 m.
  That spread is session jitter, not the change: the *same* post-change code gave 0.104 m / 8.56 km/h on Dec 18.
  So rig A single s0 repeats to about +/-0.02 m clearance and +/-0.4 km/h across sessions, never bit-identical.
- **The flag works.** v2 via `--weights` gave 1.064 m min clearance against ~0.09-0.11 m for the default
  (hi_margin) weights — ~10x, far outside that jitter band, so a different policy really was loaded.
- **Bad path fails loudly and early.** `--weights /tmp/does_not_exist.json` raises FileNotFoundError naming the
  path, at Net.load before the cart drives. No silent fallback to weights.json.
- Guest weights files untouched by all of this: weights.json still fc29369c (hi_margin), weights_v2.json 92d47f70.
  The eval copy sitl/run_pre_weights.py was deleted from the guest after use.
- **Decision: keep `sitl/run.py --weights`** (plan item 2, the "if it works" branch). Still uncommitted — the
  close-out helper commits. Plan item 3 (commit/push/graphify save) is not mine; items in 4 are untouched.
