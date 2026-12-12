# perception (leaf P)

`rigs.py` runs in the guest (`~/carla-env/bin/python`) and implements the contract interface: `RIGS`, `make_rig(name, world, anchor, tick_dt)`, `Rig.counts / actors / on_tick(frame) / sectors_cm() / destroy()`, plus `Rig.layers()` (per sensor kind, for checks).

## Output
- 72 sectors, sector i = azimuth [5i, 5i+5) deg clockwise from forward, horizontal range **from the cart centre (the anchor)** in cm. 65535 = no data, 4001 = clear to 40 m. `none` always returns `[4001]*72`.
- Fusion is a per-sector minimum over sensors. Ultrasonic and radar contribute only hits; cameras (full 360 coverage in every rig) give 4001 for sectors they see with no obstacle.
- An "obstacle" is any point 0.25-2.0 m above the road and outside the cart footprint (+-1.31 m x +-0.72 m). That removes the ground and the cart body by geometry alone. Nothing reads obstacle actors, positions or bounding boxes.

## Sensors (anchor frame: x forward, y right, z up from the road)
- Cameras: `sensor.camera.depth`, 160x120, FOV 90, pitch -10 deg, `sensor_tick` 0.19 s (every 4th tick at 20 Hz, about 5 Hz). They are mounted on the roof edge at z = 2.0 m (roof rectangle x -1.19..1.10, y +-0.6) with yaw every 360/n deg (A n=8, B n=6, C n=4). Each depth pixel is back-projected with the pinhole model (CARLA depth = planar z-depth). The rig keeps the last sectors between frames.
- LiDAR (C): 4 x `sensor.lidar.ray_cast` at the corners (+-1.25, +-0.66, 0.9). 16 channels, -20..+5 deg, 40 m range, one 360-deg sweep per tick, about 1 deg step, noise 1 cm, CARLA default dropoff.
- Radar: `sensor.other.radar`, 30 x 10 deg, 40 m, at (+-1.25, 0, 0.5). B has a forward radar; C has forward plus a yaw-180 radar. Detections (depth, azimuth, altitude) go through the same height filter.
- Ultrasonic (B): 10 x `sensor.other.obstacle`, `distance` 4 m, `hit_radius` 0.15 m, at z = 0.35. Front 3 (yaw -30/0/30), rear 3 (yaw -150/180/150), 2 per side (yaw +-90). **Why the obstacle sensor:** it is a real sensor actor attached to the anchor (so the counts are measurable), and it is a narrow swept-sphere trace along the sensor axis, which is what an ultrasonic cone does. `world.cast_ray` would not be an actor. The event distance is the travel of the sphere centre, so the code adds `hit_radius` back and then Gaussian noise (sigma 2 cm, seeded). A hit fills about 15 deg of sectors around the hit bearing.
- Synchronous mode: data for frame N arrives after tick N. LiDAR and radar produce one measurement every tick, so `on_tick(frame)` blocks (timeout 5 s) until it has the measurement with `frame >= N`. Cameras (every 4th tick) and the obstacle sensor (sends events only on a hit) are drained without blocking, so they can lag by up to 1 tick. An ultrasonic hit counts while its frame is >= N-1.

## Checks (host, `python3 perception/checks/<name>.py` from ~/ardu-sim)
- `common.py` copies `rigs.py` and `checks/guest_common.py` to the guest. It then runs the probe under `flock ~/ardu-sim/carla.lock` and the host evaluates the RESULT lines.
- Test pose: lane 35 m along from spawn 0, about (3.68, 288.11) yaw 10.6. No props are within 25 m. The nearest structure is 21.3 m to the right (sector 17). The probe uses `Kart(cams=0)` (closed in finally). The test box is `static.prop.box03` (0.53 x 0.78 x 0.65 m), role `ardusim_obstacle`, destroyed in finally and swept again before close.
- counts (P1): counts sensors whose `parent` is the anchor in `world.get_actors()`, and the relative yaw of each radar. Controls: nothing is attached before a rig or after `destroy()`, and `none` attaches nothing and outputs all 4001.
- detect (P2): empty road gives nothing < 20 m in any sector and 0 unknown sectors (negative control). A box with its near face 6.0 m ahead must read 6 +- 1 m in -20..+20 deg. Mirror control: with the box 1.2 m to the right, the right sectors and every sensor kind see it, and the left side stays > 20 m.
- rear (P3): a box with its near face 3.0 m behind the centre must read 3 +- 1 m in 150..210 deg, per required kind (A camera, B ultrasonic, C LiDAR + radar), with the forward sectors (+-30 deg) > 20 m. Empty-road rear > 20 m is the negative control.
- selfhit (P5): Kart(spawn=2), as in sitl/run.py, with no obstacles. Each rig is held for 8 ticks, then driven 100 ticks at full throttle. From the first camera frame on, every sector must read >= 12 m. The only scenery inside 20 m is at 260 deg, 16.4 m, seen by both camera and LiDAR.
- cost (P4): 100 ticks of driving at throttle 0.5 per rig gives wall-clock ticks/s, which must be >= 0.5. All sectors must be known at the end.
- Mutation run (by hand, then reverted): with the camera y-axis flipped, detect fails for all rigs. With 8 ultrasonics instead of 10, counts fails.

## Known limits
- Ghost cart (fixed 2026-10-31 in campus-build `CartBody._place`, which now moves the mesh with the anchor). Before the fix, a copy of the cart was left at the spawn point. It produced the 170-180 deg / 132 cm return in episodes and the "rear 33.75 m" reading at the spawn-0 test pose.
- The cart mesh roof (z 1.88-1.90) reaches back to x -1.17. Rear-facing cameras were mounted at x -0.90 and looked down onto it: the bottom 37% of the rear image was roof, which hid the 3 m box. The rear roof-edge mounts are now at x -1.19 (cameras with yaw > 90 deg). Front and side mounts are unchanged. LiDAR, radar and ultrasonic do not hit the mesh.
- Canopy self-mask: the roof cameras sit 5 cm above the cart's own roof, so points with z >= 1.75 inside |x| < 1.33, |y| < 0.91 are dropped. This is needed because the rendered mesh is not always at the anchor yaw. Parked at spawn 2, ground truth reports mesh yaw 0.0 vs anchor -168.9, and the cameras see the roof skewed by about 11 deg, with corners out to y 0.81 (sectors 125 / 310 deg, 0.92-0.95 m). A campus-build issue; respawning the mesh unattached did not fix it. Below 1.75 m the footprint mask applies, so obstacles 0.3 m beyond the body stay visible.
- Rear camera blind zone (camera at x -1.19, z 2.0, lowest ray -46.9 deg): the top of a 0.65 m box is visible from about 2.45 m behind the cart centre.
- The box03 test object is 0.65 m tall. It is smaller than the contract's scenario obstacle (>= 0.8 m), and a smaller object is the harder case.
- Height band 0.25-2.0 m: curbs and low objects (< 0.25 m) are invisible by design. Overhangs above 2.0 m are ignored. The anchor has yaw only, so the road slope over 40 m directly shifts the band.
- Camera blind zone (vertical FOV): the top of an object of height h is only visible beyond 0.94 x (2.0 - h) m from the camera, which is 1.3 m for the 0.65 m box. Ultrasonic covers that zone in B, LiDAR in C, and nothing in A.
- Cameras update at about 5 Hz with up to 1 tick extra latency. At 24 km/h that is up to about 1.6 m of travel between updates.
- Ranges are from the cart centre. The front bumper is at +1.19 m, so ArduPilot margins must allow for that.
- Ticks/s are measured while leaf S shares the CPU (ArduPilot build), so they vary from run to run.
