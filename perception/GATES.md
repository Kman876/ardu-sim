# Gates: sensor rigs A/B/C turning CARLA sensors into ArduPilot obstacle distances (leaf P)

OWNS: perception/**

Scope: perception/rigs.py builds three rigs on the Kart's anchor actor (kart.car.anchor) and fuses them into 72 sectors of 5 degrees, sector i = [5i, 5i+5) degrees clockwise from forward, distances in cm, 65535 = unknown, max range+1 = clear. Rig A: 8 cameras only. Rig B: 6 cameras, 10 ultrasonic, 1 forward radar. Rig C: 4 cameras, 4 LiDAR, 2 radars (one forward, one rearward). Cameras give distance only through camera geometry (CARLA depth camera back-projected, ground and the cart itself removed by height), never through ground-truth actor lookups. Ultrasonic = short-range narrow-cone distance sensors (CARLA obstacle sensor or ray casts, max 4-5 m, noise on). Host source in perception/, deployed to guest ~/ardu-sim/perception. Any command that ticks CARLA runs under `flock ~/ardu-sim/carla.lock` in the guest.

- [x] P1: sensor counts are measured from live CARLA actors attached to the kart anchor: rig A 8 cameras and nothing else; rig B 6 cameras + 1 radar + 10 ultrasonic units; rig C 4 cameras + 4 LiDAR + 2 radars with one radar yawed about 180 degrees
  CHECK: python3 perception/checks/counts.py
  EXPECT: RIG COUNTS OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=6c2b848eecdb3e1f21df04260d68d9e55b4626522a9b74c8e34a109e84d0ce81; exit=0; EXPECT=matched; output-sha256=25256f2f3999cb4f969636b24cbc29d2008e0153da5ebcbdeedf5c186d366cfa; output-bytes=578; shell=/bin/sh; cwd=$HOME/ardu-sim/perception; path=2fbc3a0f62f5/8 entries

- [x] P2: with a box 6 m ahead in the lane every rig reports it in the forward sectors (+-20 degrees) at 6 m within 1 m, and on the same empty road every rig reports nothing closer than 20 m in any sector (positive and negative control), including from the 360 degree views
  CHECK: python3 perception/checks/detect.py
  EXPECT: RIG DETECT OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=7d76f6ba09417633ef6bd56d760797f84435af08eaf673ce344cb707e5f2b438; exit=0; EXPECT=matched; output-sha256=68c63d1064f71bafc4c64ed8713988bd46731058cf2fd020d9eba3550a0e4147; output-bytes=1382; shell=/bin/sh; cwd=$HOME/ardu-sim/perception; path=2fbc3a0f62f5/8 entries

- [x] P3: a box placed behind the kart is reported in the rear sectors (180 +-30 degrees) by rig A, rig B (ultrasonic) and rig C (LiDAR/rear radar) and not in the forward sectors
  CHECK: python3 perception/checks/rear.py
  EXPECT: RIG REAR OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=373ef166ffd0850fc6221da1d42837aa6d748ee20b312abef8c4924b6487c186; exit=0; EXPECT=matched; output-sha256=608e786202f3088c32be5dcfde5a1ad6e836498ef8429fd61e2dbf68b45c7766; output-bytes=921; shell=/bin/sh; cwd=$HOME/ardu-sim/perception; path=2fbc3a0f62f5/8 entries

- [x] P4: measured cost per rig is printed (ticks per second at 20 Hz sync, wall-clock) and every rig sustains at least 0.5 ticks per second so a 60 s drive is possible
  CHECK: python3 perception/checks/cost.py
  EXPECT: RIG COST OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=92f9cec15c7cd00dfd1178afc299059c60d22499930157f176467fb67ce1ea80; exit=0; EXPECT=matched; output-sha256=c8afd206c78b2203285d6fc73bdefcc8abbff915370d471225a5a56309364438; output-bytes=388; shell=/bin/sh; cwd=$HOME/ardu-sim/perception; path=2fbc3a0f62f5/8 entries

- [x] P5: no self-hits or ghost returns in the real episode setting: Kart(spawn=2, cams=0) as in sitl/run.py, no obstacles, each of rigs A/B/C held for 8 ticks and then driven 100 ticks at full throttle (~17 m, up to 6 m/s); from the first camera frame on, all 72 fused sectors read >= 12 m with none unknown, on every tick
  CHECK: python3 perception/checks/selfhit.py
  EXPECT: RIG SELFHIT OK
  EVIDENCE: automatic-evidence=v1; definition-sha256=57dc57ba565a1e28f44f5b16d34e8a32aa21edebcf1801fa603ebae3467135d1; exit=0; EXPECT=matched; output-sha256=8dc50bdb4cf5e011601f4fd991bd0e5b72e5b1196f2137255726008117d412da; output-bytes=561; shell=/bin/sh; cwd=$HOME/ardu-sim/perception; path=2fbc3a0f62f5/8 entries
