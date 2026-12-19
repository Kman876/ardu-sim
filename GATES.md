# Gates: ArduPilot Rover in the CARLA kart, three sensor rigs compared

OWNS: GATES.md eval/** CONTRACT.md

Scope: the real ArduPilot Rover firmware (SITL) drives the kart in CARLA through a lockstep bridge; rigs none/A/B/C run the same three scenarios (clear, single, chicane) and the measured results are reported honestly.

- [x] R1: both leaf ledgers (sitl, perception) pass on re-verification
  CHECK: node /home/kaif/.claude/skills/unlazy/scripts/gate-check.mjs --status sitl/GATES.md perception/GATES.md
  EXPECT: /ALL MET|all gates met/i
  EVIDENCE: automatic-evidence=v1; definition-sha256=908f204e03313968196c24e3d4a8734181627f006acfc96c666d39ed479eca45; exit=0; EXPECT=matched; output-sha256=f572f2e082ddac040dffffe6aff5a3aa1dc6c11728c12ca11a5bb3b7f96d0900; output-bytes=52; shell=/bin/sh; cwd=/home/kaif/ardu-sim; path=2fbc3a0f62f5/8 entries

- [x] R2: all 30 episodes (4 rigs x 3 scenarios at seed 0, plus seeds 1 and 2 for the baseline and for rigs A, B, C on single and chicane) have a raw result file with every metric field and the right rig/scenario labels
  CHECK: python3 eval/checks/complete.py
  EXPECT: EVAL COMPLETE runs=30 of 30
  EVIDENCE: automatic-evidence=v1; definition-sha256=cb76752e622ef637c3b841e682b3a9d05398915de25c8128aa8ff252048f5e10; exit=0; EXPECT=matched; output-sha256=33cfa89fc090770b98117fa03926896a2e6f57ead3a52c7e30609623ba90fae4; output-bytes=28; shell=/bin/sh; cwd=/home/kaif/ardu-sim; path=2fbc3a0f62f5/8 entries

- [x] R3: the no-sensor baseline collides in every single and chicane episode (3 of 3) and never in clear (so the obstacle scenarios are a real test and clear is a real control)
  CHECK: python3 eval/checks/baseline.py
  EXPECT: BASELINE CONTROL OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=b7e270e829a9bfb25adf58c9b48cb050edba10fdd0824f674ac3c52f1a9fcf4b; exit=0; EXPECT=matched; output-sha256=5d21655f049c43f4ee58aa5a979a6826646d2ff9122646b82311c500e7747d99; output-bytes=137; shell=/bin/sh; cwd=/home/kaif/ardu-sim; path=2fbc3a0f62f5/8 entries

- [x] R4: eval/REPORT.md numbers (per rig and scenario: runs, reached, finished route, crashed, stuck, min clearance, average speed) equal what is recomputed from the raw result files
  CHECK: python3 eval/checks/report_matches.py
  EXPECT: REPORT MATCHES RUNS
  EVIDENCE: automatic-evidence=v1; definition-sha256=5425016d9b038cb0b45cd9e9a99d6ba4413af46ed2d568a3c7a91c3db283d246; exit=0; EXPECT=matched; output-sha256=be039bc15ecc9bab2d9c18572a9567b78588f914e5d03b002b4ab68f8a69b2b1; output-bytes=20; shell=/bin/sh; cwd=/home/kaif/ardu-sim; path=2fbc3a0f62f5/8 entries

- [x] R5: the final report states the limits: ArduPilot Rover has no vision stack (camera rigs use depth from camera geometry), kinematic cart body, collisions only against props, one seed per cell, and that results hold only for these scenarios
  EVIDENCE: orchestrator re-read eval/LIMITS.md against the request 2026-10-31: states no vision stack (depth from camera geometry), ultrasonic emulation, kinematic body and props-only collisions, 3 runs per cell and non-repeatability, single lane, the 3 m rule near-miss, stuck cause undiagnosed, pre-fix results excluded
