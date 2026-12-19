# Gates: ArduPilot Rover SITL driving the CARLA kart (leaf S)

OWNS: sitl/**

Scope: build ArduPilot Rover (SITL) in the CARLA guest, write a lockstep bridge (ArduPilot JSON SITL interface <-> Kart in CARLA) and a MAVLink mission/obstacle runner, so the unmodified ArduPilot Rover firmware code steers and throttles the cart. Host copy of the source in sitl/, deployed to guest ~/ardu-sim/sitl. Any command that ticks CARLA must run under `flock ~/ardu-sim/carla.lock` in the guest (one ticking client at a time).

- [x] S1: the ArduPilot Rover SITL binary is built in the guest and runs (prints an ArduRover version)
  CHECK: python3 sitl/checks/built.py
  EXPECT: ROVER BUILT
  EVIDENCE: automatic-evidence=v1; definition-sha256=e36a2251b2ffc24243e38909e38983704db4ca06993baad128d1b7efa1bbc67d; exit=0; EXPECT=matched; output-sha256=f20d4893abfbee1be9a35c374c65446f28a5fb2568b5aa402305d51ede1fa20c; output-bytes=64; shell=/bin/sh; cwd=/home/kaif/ardu-sim/sitl; path=2fbc3a0f62f5/8 entries

- [x] S2: with no obstacles, ArduPilot (AUTO mode, 4-waypoint mission on open road) drives the kart to within 3 m of the last waypoint, 0 collisions, peak speed at most 24.1 km/h, and a control run with ArduPilot not connected leaves the kart within 1 m of its start
  CHECK: python3 sitl/checks/drive.py
  EXPECT: SITL DRIVE OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=142932656b950c0513e61bf99b5cb9025d89a465657dcdd09e76a23ff546aa92; exit=0; EXPECT=matched; output-sha256=66bb98de3e15b300e30dbdf0f726b0792c6b34a85b778042fb0be85d6933b4b7; output-bytes=827; shell=/bin/sh; cwd=/home/kaif/ardu-sim/sitl; path=2fbc3a0f62f5/8 entries

- [x] S3: an obstacle reported only through the MAVLink proximity input (a fake wall 4 m ahead) makes Rover stop or divert (never crosses the wall line), while the same mission with no wall reaches its goal
  CHECK: python3 sitl/checks/obstacle_input.py
  EXPECT: OBSTACLE INPUT OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=505b67bf4bf177b22281b56c93a394e02fd9eb6a169f5b9e1ae5f494f6319029; exit=0; EXPECT=matched; output-sha256=c725e308d7d7385c06d16d8a0d71722ab8a0577572e9e50e05d375b80e320471; output-bytes=831; shell=/bin/sh; cwd=/home/kaif/ardu-sim/sitl; path=2fbc3a0f62f5/8 entries

- [x] S4: the episode API exists and returns metrics: sitl/run.py --rig none --scenario clear prints a JSON line with reached, collisions, min_clearance_m, sim_seconds, wall_seconds, avg_speed_kmh
  CHECK: python3 sitl/checks/api.py
  EXPECT: EPISODE API OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=4384f7d512cc251fb943e66565f69f3fbd3288d46ec99ec199dd9d8d876baff4; exit=0; EXPECT=matched; output-sha256=8ae4e75680bb2f10a2d1fba881a8fe4f7ce1e022f9f6a9ee3f2f1dcd421b0d7a; output-bytes=859; shell=/bin/sh; cwd=/home/kaif/ardu-sim/sitl; path=2fbc3a0f62f5/8 entries
