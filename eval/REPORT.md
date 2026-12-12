# ArduPilot Rover in CARLA, rigs compared

<!-- table:start -->
| rig | scenario | runs | reached (within 3 m of goal) | finished route, no crash | crashed | stuck (time limit) | min clearance m | avg km/h |
|---|---|---|---|---|---|---|---|---|
| none | clear | 3 | 3 | 3 | 0 | 0 | - | 10.6 |
| none | single | 3 | 0 | 0 | 3 | 0 | 0.01 | 9.7 |
| none | chicane | 3 | 0 | 0 | 3 | 0 | 0.00 | 10.1 |
| A | clear | 1 | 1 | 1 | 0 | 0 | - | 10.4 |
| A | single | 3 | 1 | 3 | 0 | 0 | 2.07 | 6.8 |
| A | chicane | 3 | 2 | 2 | 0 | 1 | 0.87 | 4.3 |
| B | clear | 1 | 1 | 1 | 0 | 0 | - | 10.4 |
| B | single | 3 | 0 | 3 | 0 | 0 | 1.97 | 6.7 |
| B | chicane | 3 | 1 | 1 | 0 | 2 | 0.52 | 3.2 |
| C | clear | 1 | 1 | 1 | 0 | 0 | - | 10.5 |
| C | single | 3 | 3 | 3 | 0 | 0 | 2.28 | 6.7 |
| C | chicane | 3 | 1 | 1 | 0 | 2 | 0.77 | 3.1 |
<!-- table:end -->

## What this does and does not show

- **ArduPilot Rover is not a vision AI.** It is the real Rover firmware (V4.6.3, unmodified code, SITL build) doing waypoint driving plus obstacle avoidance from a proximity feed. It has no camera stack. The camera rigs therefore feed it distances computed from CARLA depth cameras (camera geometry back-projected, ground and the cart's own body removed by height). That is an upper bound for a learned vision system, not a Tesla-style neural network.
- **Ultrasonic = CARLA's obstacle sensor** (4 m, 0.15 m sweep, 2 cm noise); CARLA has no ultrasonic sensor.
- **Only these scenarios:** one westbound campus lane (130 m straight, 3.35 m wide), static prop obstacles (0.64 m wide, 0.85 m tall) at 50 m (single) and 40 m / 65 m (chicane). No traffic, pedestrians, rain, night, junctions, slopes or reversing.
- **Kinematic cart body:** wheelbase 1.632 m, minimum turn radius 2.9 m, 24 km/h cap, no slip or suspension, collisions only against props (not map geometry). Cruise speed was set to 3.5 m/s (12.6 km/h), so average speeds in the table are far below the 24 km/h limit.
- **Counts, not statistics:** 3 runs per obstacle cell (seeds 0, 1, 2), 1 run for the clear road with sensors. The simulator is not repeatable run to run (the same rig and scenario gave 0.94 m then 0.52 m clearance), so treat 3 runs as a rough indication.
- **"Reached" uses the rule fixed before the runs: within 3.0 m of the goal point.** Eight episodes completed the whole route and stopped 3.02 to 3.09 m from the goal, missing that rule by 2 to 9 cm; the table therefore also has a "finished route, no crash" column. Both are reported; the preset rule was not changed after seeing results.
- **"Stuck" episodes** ended at the 120 s limit with the cart stopped about 61 m along, 1 to 2 m short of the second obstacle, never crashed. The cause was not diagnosed. My unverified guess is that Rover's 2.5 m avoidance margin plus a 0.8 m side-to-side chicane leaves it no allowed path, so it stops.
- **Results before a bug fix are not used.** In the first pass the cart body mesh did not follow the cart (a ghost cart behind it was seen by the cameras); that was fixed and everything reported was re-run. In that first pass rig B had one crash in the two-obstacle run; the saved files are in eval/results_v1.
- Tuned ArduPilot parameters are one shared set for all rigs (sitl/rover.parm); no per-rig tuning.
