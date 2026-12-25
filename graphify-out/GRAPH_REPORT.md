# Graph Report - ardu-sim  (2026-12-19)

## Corpus Check
- 91 files · ~106,309 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 21 file(s) not represented in the graph (top: .csv 18, (none) 1, .pl 1)

## Summary
- 382 nodes · 630 edges · 30 communities (14 shown, 16 thin omitted)
- Extraction: 97% EXTRACTED · 3% INFERRED · 0% AMBIGUOUS · INFERRED: 16 edges (avg confidence: 0.9)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `5fc9af42`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- sys
- net.py
- base_policy.py
- 2026-12-10 — Phase 2 started
- rigs.py
- scenarios.py
- Bridge
- run.py
- rl.py
- Phase 2 Evaluation Report: Neural Braking Policy
- guest_common.py
- ArduPilot Rover in CARLA, rigs compared
- mutate.sh
- LIMITS.md
- run_phase2_eval.sh
- GATES.md
- perception/GATES.md
- deploy.sh
- sitl/GATES.md
- Progress
- _bin3
- eval/checks/common.py
- Rig
- perception (leaf P)
- RoadEnvelope
- README.md

## God Nodes (most connected - your core abstractions)
1. `2026-12-10 — Phase 2 started` - 28 edges
2. `main()` - 20 edges
3. `Net` - 17 edges
4. `Progress` - 11 edges
5. `Phase 2 Evaluation Report: Neural Braking Policy` - 11 edges
6. `Bridge` - 10 edges
7. `_normalise_tick()` - 9 edges
8. `train()` - 9 edges
9. `train_v2()` - 9 edges
10. `run_episode()` - 8 edges

## Surprising Connections (you probably didn't know these)
- `Step 0: Radar velocity already fixed` --references--> `_bin3()`  [INFERRED]
  .vibe-wise/progress.md → perception/rigs.py
- `Learner's corrections to my analysis (both verified in code)` --references--> `_bin()`  [INFERRED]
  .vibe-wise/progress.md → perception/rigs.py
- `Step 1: Dense waypoints (implemented)` --references--> `_fill_lane()`  [INFERRED]
  .vibe-wise/progress.md → sitl/scenarios.py
- `Step 1: Dense waypoints (implemented)` --references--> `geometry_check()`  [INFERRED]
  .vibe-wise/progress.md → sitl/scenarios.py
- `main()` --uses--> `Net`  [INFERRED]
  sitl/run.py → learn/net.py

## Import Cycles
- None detected.

## Communities (30 total, 16 thin omitted)

### Community 0 - "sys"
Cohesion: 0.09
Nodes (11): from_prolog(), generate(), load(), _sha(), deploy(), finish(), probe(), deploy() (+3 more)

### Community 1 - "net.py"
Cohesion: 0.09
Nodes (12): backward_v2(), _gradient_check(), load_traces(), load_traces_v2(), Net, _normalise_tick(), _safe_speed(), safety_penalty() (+4 more)

### Community 2 - "base_policy.py"
Cohesion: 0.07
Nodes (20): _bearing_span(), BlockedLane, fits_beside(), gap_if_passing(), in_my_lane(), in_my_path(), in_oncoming_lane(), is_stationary() (+12 more)

### Community 3 - "2026-12-10 — Phase 2 started"
Cohesion: 0.08
Nodes (26): 2026-12-10 — Phase 2 started, 2026-12-11 — Chicane collision diagnosis, 2026-12-11 — Rig D diagnosis (attempt 1-3), 2026-12-11 — Rig D road envelope filter (fix attempt 2), 2026-12-11 — Step 2: Collect post-fix training traces (revised), 2026-12-11 — Step 3: learn/net.py built, 2026-12-11 — Step 4: eval/brake_metrics.py built, 2026-12-11 — Step 5: --brake net wired into run.py (+18 more)

### Community 5 - "scenarios.py"
Cohesion: 0.09
Nodes (19): sitl/ - ArduPilot Rover SITL drives the CARLA kart (leaf S), box(), _cross(), _fill_lane(), footprint(), geometry_check(), _inside(), kerb_quads() (+11 more)

### Community 6 - "Bridge"
Cohesion: 0.11
Nodes (6): ardu-sim contract (shared by leaf S = sitl/, leaf P = perception/, orchestrator = eval/), Environment facts, Interface between the leaves, Ownership, Bridge, pwm_to_unit()

### Community 7 - "run.py"
Cohesion: 0.16
Nodes (8): front_along(), log(), main(), account(), make_rig(), NoneRig, to_latlon_e7(), wall_poly()

### Community 8 - "rl.py"
Cohesion: 0.11
Nodes (8): emit_ticks(), obstacle_metrics(), run_metrics(), add_exploration_noise(), episode_return(), policy_gradient_update(), rl_finetune(), run_episode()

### Community 9 - "Phase 2 Evaluation Report: Neural Braking Policy"
Cohesion: 0.13
Nodes (14): Analysis of Findings, Extended Scenarios — Rig A (hi_margin), Extended Scenarios — Rig D (v2 weights), Files, hug.pl Grading, Key Findings, Phase 2 Evaluation Report: Neural Braking Policy, Rig A (Camera Only) — hi_margin weights (+6 more)

### Community 10 - "guest_common.py"
Cohesion: 0.21
Nodes (7): emit(), place(), run(), setup(), spawn_box(), sweep(), make_rig()

### Community 23 - "Progress"
Cohesion: 0.12
Nodes (14): _bin(), 2026-11-20 — Learner design decisions (Step 3), 2026-11-20 — Learner's direction: learned braking, Prolog-supervised, 2026-11-20 — LHD lane move implemented and re-baselined, 2026-11-20 — Step 2 complete: baseline measured (rig D), 2026-11-20 — Step 3 implemented: rules/hug.pl, 2026-11-20 — Step 4 failed as predicted, and why, Facts established (measured, not assumed) (+6 more)

### Community 24 - "_bin3"
Cohesion: 0.22
Nodes (5): _bin3(), _road_filter(), _rot(), _Sensor, Step 0: Radar velocity already fixed

### Community 25 - "eval/checks/common.py"
Cohesion: 0.36
Nodes (5): expected(), load(), path(), runs(), summary()

### Community 27 - "perception (leaf P)"
Cohesion: 0.33
Nodes (5): Checks (host, `python3 perception/checks/<name>.py` from ~/ardu-sim), Known limits, Output, perception (leaf P), Sensors (anchor frame: x forward, y right, z up from the road)

## Knowledge Gaps
- **16 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `2026-12-10 — Phase 2 started` connect `2026-12-10 — Phase 2 started` to `_bin3`, `scenarios.py`, `Progress`?**
  _High betweenness centrality (0.144) - this node is a cross-community bridge._
- **Should `sys` be split into smaller, more focused modules?**
  _Cohesion score 0.08961593172119488 - nodes in this community are weakly interconnected._
- **Why does `Step 1: Dense waypoints (implemented)` connect `scenarios.py` to `2026-12-10 — Phase 2 started`?**
  _High betweenness centrality (0.087) - this node is a cross-community bridge._
- **Should `net.py` be split into smaller, more focused modules?**
  _Cohesion score 0.09268292682926829 - nodes in this community are weakly interconnected._
- **Why does `Bridge` connect `Bridge` to `run.py`?**
  _High betweenness centrality (0.066) - this node is a cross-community bridge._
- **Should `base_policy.py` be split into smaller, more focused modules?**
  _Cohesion score 0.06666666666666667 - nodes in this community are weakly interconnected._
- **Should `2026-12-10 — Phase 2 started` be split into smaller, more focused modules?**
  _Cohesion score 0.07692307692307693 - nodes in this community are weakly interconnected._