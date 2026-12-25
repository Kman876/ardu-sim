# sitl/ - ArduPilot Rover SITL drives the CARLA kart (leaf S)

- Firmware: ArduPilot tag `Rover-4.6.3` (commit 3fc7011a), shallow clone in the guest `~/ardu-sim/ardupilot`,
  `./waf configure --board sitl && ./waf rover -j3` (built with `~/carla-env/bin/python`, which also has pymavlink,
  empy 3.3.4, pexpect, future, dronecan, setuptools<70). Binary: `build/sitl/bin/ardurover`, unmodified.
- `bridge.py`: lockstep JSON-SITL bridge. 200 Hz physics (one CartBody bicycle step per ArduPilot servo packet), CARLA
  ticked every 0.05 s sim (20 Hz) and the rig drained after each tick. CARLA x/y/z -> NED x/y/-z, yaw equal.
  Before AUTO the world is not ticked (cart parked) so the ~44 s sim ArduPilot boot/EKF/arm costs ~3 s wall.
- `run.py`: one episode, one JSON line (contract keys + `peak_speed_kmh`, `dist_from_start_m`, `max_front_m`,
  `end_reason`, `rig_counts`). Uses `perception/rigs.make_rig` (guest `~/ardu-sim/perception`), stub `none` if missing.
  Mission upload, arm (no arming checks disabled), AUTO over MAVLink; OBSTACLE_DISTANCE (72 x 5 deg, body FRD, 20-4000 cm)
  at 10 Hz sim from `rig.sectors_cm()`. `reached` = final distance to goal <= 3 m and no collision.
  Ends at goal (<= 2 m), ArduPilot "mission complete", first collision, leaving AUTO, or 120 s sim after AUTO.
  Test-only flags: `--wall-at D`, `--truth-prox` (ground-truth obstacle footprints, a debug upper bound, not a rig),
  `--no-autopilot S`, `--time-limit S`. SITL stdout and dataflash logs of the last run: guest `~/ardu-sim/sitl/last_run/`.
- `scenarios.py`: road, obstacles, mission (frozen numbers + `verify()` against the CARLA map; run it in the guest).
- `rover.parm`: the one shared parameter set (comments say why each value). `deploy.sh`: host -> guest copy.
- Checks (host python3): `checks/built.py`, `drive.py`, `obstacle_input.py`, `api.py`.

Wall clock: a clear episode ~30 s, an obstacle episode 50-60 s, a 120 s time-out ~100 s (CARLA ticks at ~20-25/s with no
cameras; rig cameras slow this down).

Known limits: the cart is a kinematic bicycle model (no reverse, no slip, 24 km/h cap, drag 0.15/s coasting); collisions
are only against prop footprints (not kerbs/map geometry); flat ground (IMU has no pitch/roll); no sensor/GPS noise in SITL.
`Kart(spawn=2)` puts the cart centre 1.6 m ahead of the spawn point (campus-build/cart_body.py init sign; not changed here).
Rover cannot back out of a dead end (reverse becomes brake; AVOID_BACKUP_SPD 0), so a stop in front of an obstacle can
last to the time limit. ArduPilot's stop-mode avoidance lets the turning cart creep ~1 m inside AVOID_MARGIN (fake wall
4 m ahead: front bumper stops at 3.77 m). ArduPilot quirk found: AC_Avoid::adjust_speed compares the backup-velocity angle
with the heading without wrapping, so near 180 deg headings (this road is ~190 deg) "back away" becomes reverse.
With AVOID_MARGIN 2.5 the cart will not squeeze through gaps narrower than ~5 m around an obstacle centre: it uses the
adjacent lane or the sidewalk side (no kerb collision) instead of the 2.16 m in-lane gap.
