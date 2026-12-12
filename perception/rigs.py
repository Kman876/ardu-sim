"""Sensor rigs A/B/C for the CARLA kart, fused into 72 sectors of 5 deg (cm) for ArduPilot OBSTACLE_DISTANCE.
Runs in the guest (~/carla-env/bin/python). Every distance comes from a real CARLA sensor actor attached to the kart anchor;
nothing here looks up obstacle actors, positions or bounding boxes.

Frame: the anchor sits on the road under the cart centre, x forward, y right, z up (UE). Distances are horizontal ranges from
the cart centre; sector i = azimuth [5i, 5i+5) deg clockwise from forward. 65535 = no data, 10001 = clear to 100 m.
Ground and the cart itself are removed by geometry only: keep points 0.25-2.0 m above the road and outside the footprint.
Usage: rig = make_rig("B", world, kart.car.anchor, kart.dt); after each `frame = world.tick()`: rig.on_tick(frame); rig.sectors_cm()
"""
import math, queue
import numpy as np
import carla

# MAX_M raised 40 -> 100 m (2026-11-20): the braking policy needs the long view, and the LiDAR can do it.
# CLEAR is the sentinel for "nothing out to MAX_M", so it must stay MAX_M*100 + 1 cm and fit in the uint16 the
# OBSTACLE_DISTANCE message uses. sitl/run.py must declare the same max_distance or ArduPilot clips the range.
NSEC, MAX_M, US_MAX_M, CLEAR, UNKNOWN = 72, 100.0, 4.0, 10001, 65535
RADAR_PPS = int(__import__('os').environ.get('RADAR_PPS', 30000))  # radar points/s; sweep with RADAR_PPS=... to retune
H_UNKNOWN, V_UNKNOWN, V_SANE_M_S = -1, -32768, 50.0   # 50 m/s = 180 km/h: anything beyond is a sensor artefact, not traffic    # height cm / closing speed cm/s sentinels: "not measured", never "zero"
Z_LO, Z_HI = 0.25, 2.0                      # height band above the road that counts as an obstacle
FOOT_X, FOOT_Y = 1.19 + 0.12, 0.60 + 0.12   # cart half length / half width + margin: hits inside are the cart body
CAM_W, CAM_H, CAM_FOV, CAM_TICK, CAM_Z, CAM_PITCH = 160, 120, 90.0, 0.19, 2.0, -10.0  # 0.19 s -> every 4th tick at 20 Hz
US_Z, US_RADIUS, US_NOISE = 0.35, 0.15, 0.02    # ultrasonic: bumper height, sweep radius (narrow cone), 2 cm noise
# cameras sit on the roof edge, just above it. The cart mesh roof (z 1.88-1.90) reaches back to x -1.17 (measured from the depth
# cameras, 2026-10-31); a rear camera at -0.90 looked down onto its own roof (bottom 37% of the image), hiding a box 3 m behind.
ROOF_X, ROOF_Y = (-1.19, 1.10), 0.60
# canopy self-mask: the roof cameras sit 5 cm above the cart's own roof (z 1.83-1.95). The rendered mesh is not always at the anchor
# yaw (parked at spawn 2 it renders ~11 deg skewed, corners out to x 1.05..1.28, y 0.81; diagnosed 2026-10-31), so mask the roof
# plane over the skewed-roof envelope + ~0.05-0.1 m. Only z >= 1.75 is masked: below that FOOT_* applies and obstacles 0.3 m
# beyond the body stay visible.
CANOPY_Z, CANOPY_X, CANOPY_Y = 1.75, 1.33, 0.91


class RoadEnvelope:
    """Fast drivable-corridor filter using the LANE centreline from sitl/scenarios."""
    def __init__(self, lane_table, lane_width):
        ds = sorted(lane_table)
        x0, y0, yaw0 = lane_table[ds[0]]
        self.origin = np.array([x0, y0])
        r = math.radians(yaw0)
        self.fwd = np.array([math.cos(r), math.sin(r)])      # along-road unit vector
        self.right = np.array([-math.sin(r), math.cos(r)])    # lateral unit vector (right of travel)
        w = lane_width
        self.lat_lo = -w / 2 - 0.3   # own kerb + 0.3 m margin
        self.lat_hi = w + 0.3          # oncoming lane centre + 0.3 m: sees head-on traffic, not far-side buildings

    def on_road(self, wx, wy):
        """Boolean mask: True for world-frame points inside the drivable corridor."""
        dx, dy = wx - self.origin[0], wy - self.origin[1]
        lat = dx * self.right[0] + dy * self.right[1]
        return (lat > self.lat_lo) & (lat < self.lat_hi)


def _road_filter(x_anc, y_anc, z_anc, anchor_tf, envelope, v_anc=None):
    """Drop anchor-frame points that fall outside the drivable corridor in world coordinates."""
    if envelope is None:
        return (x_anc, y_anc, z_anc) if v_anc is None else (x_anc, y_anc, z_anc, v_anc)
    loc = anchor_tf.location; rot = anchor_tf.rotation
    cy, sy = math.cos(math.radians(rot.yaw)), math.sin(math.radians(rot.yaw))
    wx = loc.x + cy * x_anc - sy * y_anc
    wy = loc.y + sy * x_anc + cy * y_anc
    keep = envelope.on_road(wx, wy)
    if v_anc is None:
        return x_anc[keep], y_anc[keep], z_anc[keep]
    return x_anc[keep], y_anc[keep], z_anc[keep], v_anc[keep]


def _roof_edge(yaw):  # point where a ray from the centre at `yaw` leaves the roof rectangle
    dx, dy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    t = min((ROOF_X[1] if dx > 0 else -ROOF_X[0]) / abs(dx) if abs(dx) > 1e-9 else 1e9, ROOF_Y / abs(dy) if abs(dy) > 1e-9 else 1e9)
    return dx * t, dy * t


def _cams(n):
    return [("camera", _roof_edge(i * 360 / n) + (CAM_Z,), i * 360 / n) for i in range(n)]


US10 = [("ultrasonic", (1.25, y, US_Z), yaw) for y, yaw in ((-0.4, -30), (0.0, 0), (0.4, 30))] \
     + [("ultrasonic", (-1.25, y, US_Z), yaw) for y, yaw in ((-0.4, -150), (0.0, 180), (0.4, 150))] \
     + [("ultrasonic", (x, s * 0.66, US_Z), s * 90) for s in (-1, 1) for x in (0.6, -0.6)]
LIDAR4 = [("lidar", (sx * 1.25, sy * 0.66, 0.9), 0) for sx, sy in ((1, -1), (1, 1), (-1, -1), (-1, 1))]  # FL, FR, RL, RR
RADAR_F, RADAR_R = ("radar", (1.25, 0.0, 0.5), 0), ("radar", (-1.25, 0.0, 0.5), 180)
CAM5_FB = [("camera", _roof_edge(y) + (CAM_Z,), y) for y in (-45, 0, 45, 150, 210)]  # 3 front, 2 rear
# rig D lidars at the roof corners, just above the roof (canopy mask drops the roof plane, z >= CANOPY_Z)
LIDAR4_ROOF = [("lidar", (sx * 1.15, sy * 0.58, 1.98), 0) for sx, sy in ((1, -1), (1, 1), (-1, -1), (-1, 1))]
RIGS = {"none": [], "A": _cams(8), "B": _cams(6) + US10 + [RADAR_F], "C": _cams(4) + LIDAR4 + [RADAR_F, RADAR_R],
        "D": CAM5_FB + LIDAR4_ROOF + [RADAR_F, RADAR_R]}
BP = {"camera": "sensor.camera.depth", "lidar": "sensor.lidar.ray_cast", "radar": "sensor.other.radar", "ultrasonic": "sensor.other.obstacle"}


def _bin(x, y, z):
    """numpy points in the anchor frame -> 72 sector minima in cm (UNKNOWN where no point) after the height/footprint filter."""
    keep = (z > Z_LO) & (z < Z_HI) & ~((np.abs(x) < FOOT_X) & (np.abs(y) < FOOT_Y)) & ~((z >= CANOPY_Z) & (np.abs(x) < CANOPY_X) & (np.abs(y) < CANOPY_Y))
    x, y = x[keep], y[keep]; r = np.hypot(x, y); ok = r <= MAX_M; x, y, r = x[ok], y[ok], r[ok]
    out = np.full(NSEC, UNKNOWN, dtype=np.int64)
    if r.size:
        sec = (np.degrees(np.arctan2(y, x)) % 360 // 5).astype(int) % NSEC
        np.minimum.at(out, sec, np.round(r * 100).astype(np.int64))
    return out


def _bin3(x, y, z, v=None):
    """As _bin, but also the max point height (cm) and the closing speed (cm/s) of the NEAREST point per sector.

    Returns (dist, height, closing). Sentinels: dist UNKNOWN, height H_UNKNOWN, closing V_UNKNOWN. "Unknown" is not
    "zero": only the radars measure speed, so a sector no radar covers must not read as stationary.
    Sign convention: closing > 0 means approaching (CARLA RadarDetection.velocity is towards the sensor).
    """
    keep = (z > Z_LO) & (z < Z_HI) & ~((np.abs(x) < FOOT_X) & (np.abs(y) < FOOT_Y)) & ~((z >= CANOPY_Z) & (np.abs(x) < CANOPY_X) & (np.abs(y) < CANOPY_Y))
    x, y, z = x[keep], y[keep], z[keep]
    if v is not None: v = v[keep]
    r = np.hypot(x, y); ok = r <= MAX_M
    x, y, z, r = x[ok], y[ok], z[ok], r[ok]
    if v is not None: v = v[ok]
    dist = np.full(NSEC, UNKNOWN, dtype=np.int64)
    hgt = np.full(NSEC, H_UNKNOWN, dtype=np.int64)
    vel = np.full(NSEC, V_UNKNOWN, dtype=np.int64)
    if r.size:
        sec = (np.degrees(np.arctan2(y, x)) % 360 // 5).astype(int) % NSEC
        np.minimum.at(dist, sec, np.round(r * 100).astype(np.int64))
        np.maximum.at(hgt, sec, np.round(z * 100).astype(np.int64))
        if v is not None:
            o = np.argsort(-r)                      # farthest first, so the nearest point is written last
            good = np.isfinite(v[o])
            vel[sec[o][good]] = np.round(v[o][good] * 100).astype(np.int64)
    return dist, hgt, vel


def _rot(yaw, pitch=0.0):  # sensor frame (x fwd, y right, z up) -> anchor frame, UE yaw/pitch in degrees
    cy, sy, cp, sp = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    return np.array([[cy * cp, -sy, -cy * sp], [sy * cp, cy, -sy * sp], [sp, 0.0, cp]])


class _Sensor:
    def __init__(self, rig, kind, pos, yaw, world, anchor, lib, tick_dt):
        self.kind, self.pos, self.yaw, self.q = kind, np.array(pos, float), yaw, queue.Queue()
        self.layer, self.last = np.full(NSEC, UNKNOWN, dtype=np.int64), None
        self.hgt = np.full(NSEC, H_UNKNOWN, dtype=np.int64)
        self.vel = np.full(NSEC, V_UNKNOWN, dtype=np.int64)
        b = lib.find(BP[kind]); pitch = 0.0
        if kind == "camera":
            pitch = CAM_PITCH
            for k, v in dict(image_size_x=CAM_W, image_size_y=CAM_H, fov=CAM_FOV, sensor_tick=CAM_TICK).items(): b.set_attribute(k, str(v))
            f = CAM_W / (2 * math.tan(math.radians(CAM_FOV / 2)))
            u, v = np.meshgrid(np.arange(CAM_W) + 0.5, np.arange(CAM_H) + 0.5)
            ray = np.stack([np.ones_like(u), (u - CAM_W / 2) / f, -(v - CAM_H / 2) / f], -1)  # planar depth 1 along the optical axis
            self.rays = ray.reshape(-1, 3) @ _rot(yaw, pitch).T
            far = self.pos + 20 * self.rays[(CAM_H // 2) * CAM_W:(CAM_H // 2 + 1) * CAM_W]  # centre row, 20 m out: sectors this camera sees
            self.cover = np.unique(np.degrees(np.arctan2(far[:, 1], far[:, 0])) % 360 // 5).astype(int) % NSEC
        elif kind == "lidar":  # one full 360 deg sweep per tick; 16 channels, ~1 deg horizontal step
            for k, v in dict(channels=16, range=MAX_M, upper_fov=5, lower_fov=-20, points_per_second=int(16 * 360 / tick_dt),
                             rotation_frequency=1 / tick_dt, noise_stddev=0.01, sensor_tick=0).items(): b.set_attribute(k, str(v))
        elif kind == "radar":
            # 1500 pts/s = 75 per tick over a 300 sq deg cone: a 0.64 m can at 100 m subtends 0.18 sq deg, so it was
            # hit about once a second and detection only began at 48 m. RADAR_PPS raises the density; this is the
            # braking policy's primary sensor (range + closing speed, no beam-spacing blind spot).
            for k, v in dict(horizontal_fov=30, vertical_fov=10, range=MAX_M, points_per_second=RADAR_PPS, sensor_tick=0).items(): b.set_attribute(k, str(v))
            self.cover = np.array([int((yaw + a) % 360 // 5) for a in np.arange(-15, 15.1, 2.5)])
        else:  # ultrasonic = CARLA obstacle sensor: a narrow swept sphere (capsule) along the sensor axis, event only when it hits
            for k, v in dict(distance=US_MAX_M, hit_radius=US_RADIUS, only_dynamics="false", sensor_tick=0).items(): b.set_attribute(k, str(v))
            self.rng = np.random.default_rng(len(rig.sensors))
        if b.has_attribute("role_name"): b.set_attribute("role_name", "ardusim_" + kind)
        self.R = _rot(yaw, pitch)
        self.actor = world.spawn_actor(b, carla.Transform(carla.Location(*pos), carla.Rotation(yaw=yaw, pitch=pitch)), attach_to=anchor)
        self.actor.listen(self.q.put)

    def update(self, frame, anchor_tf=None, envelope=None):
        if self.kind in ("lidar", "radar"):  # one measurement per tick: wait for this frame's data (it arrives after tick N)
            d = None
            try:
                while d is None or d.frame < frame: d = self.q.get(timeout=5.0)
            except queue.Empty: return  # shortcut: a lost measurement keeps the previous layer, warn-free
            self._use(d, anchor_tf, envelope)
        else:  # cameras fire every 4th tick, ultrasonic only on a hit: drain what has arrived (<= 1 tick latency)
            items = []
            while True:
                try: items.append(self.q.get_nowait())
                except queue.Empty: break
            if self.kind == "camera":
                if items: self._use(items[-1], anchor_tf, envelope)
            else:
                if items: self.last = items[-1]
                hit = self.last is not None and self.last.frame >= frame - 1
                self._use(self.last if hit else None, anchor_tf, envelope)

    def _use(self, d, anchor_tf=None, envelope=None):
        k = self.kind
        if k == "camera":
            a = np.frombuffer(d.raw_data, dtype=np.uint8).reshape(-1, 4).astype(np.float64)  # BGRA
            depth = 1000.0 * (a[:, 2] + a[:, 1] * 256 + a[:, 0] * 65536) / 16777215.0
            near = depth < MAX_M * 1.5; p = self.pos + depth[near, None] * self.rays[near]
            if envelope and anchor_tf:
                px, py, pz = _road_filter(p[:, 0], p[:, 1], p[:, 2], anchor_tf, envelope)
            else:
                px, py, pz = p[:, 0], p[:, 1], p[:, 2]
            lay, self.hgt, self.vel = _bin3(px, py, pz); cov = np.zeros(NSEC, bool); cov[self.cover] = True
            self.layer = np.where(lay < UNKNOWN, lay, np.where(cov, CLEAR, UNKNOWN))
        elif k == "lidar":
            pts = np.frombuffer(d.raw_data, dtype=np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
            p = pts @ self.R.T + self.pos  # no return in a sector = no data (rays end at MAX_M)
            if envelope and anchor_tf:
                px, py, pz = _road_filter(p[:, 0], p[:, 1], p[:, 2], anchor_tf, envelope)
            else:
                px, py, pz = p[:, 0], p[:, 1], p[:, 2]
            self.layer, self.hgt, self.vel = _bin3(px, py, pz)
            self.layer[self.layer == UNKNOWN] = CLEAR
        elif k == "radar":
            r = np.frombuffer(d.raw_data, dtype=np.float32).reshape(-1, 4).astype(np.float64)  # velocity, azimuth, altitude, depth
            # Column 0 is d(depth)/dt in m/s: NEGATIVE while the range shrinks. Measured 2026-11-20: driving at
            # 3.42 m/s at a static trash can gave -342 cm/s, and a stationary probe in a static world gave exactly 0.
            # Negate it so our own convention holds: closing > 0 means approaching.
            vel, az, alt, dep = -r[:, 0], r[:, 1], r[:, 2], r[:, 3]
            vel = np.where(np.abs(vel) > V_SANE_M_S, np.nan, vel)  # CARLA emits a garbage velocity on the sensor's first frame
            s = np.stack([dep * np.cos(alt) * np.cos(az), dep * np.cos(alt) * np.sin(az), dep * np.sin(alt)], -1)
            p = s @ self.R.T + self.pos
            if envelope and anchor_tf:
                px, py, pz, vel = _road_filter(p[:, 0], p[:, 1], p[:, 2], anchor_tf, envelope, vel)
            else:
                px, py, pz = p[:, 0], p[:, 1], p[:, 2]
            lay, self.hgt, self.vel = _bin3(px, py, pz, vel)
            lay[self.cover] = np.where(lay[self.cover] < UNKNOWN, lay[self.cover], CLEAR); self.layer = lay
        else:
            self.layer = np.full(NSEC, UNKNOWN, dtype=np.int64)
            self.hgt = np.full(NSEC, H_UNKNOWN, dtype=np.int64)
            self.vel = np.full(NSEC, V_UNKNOWN, dtype=np.int64)   # ultrasonic measures neither height nor speed
            if d is None: return
            dist = max(0.02, d.distance + US_RADIUS + self.rng.normal(0, US_NOISE))  # event distance = sweep-sphere centre travel
            hx, hy = self.pos[:2] + dist * np.array([math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))])
            az = math.degrees(math.atan2(hy, hx)) % 360; cm = int(round(math.hypot(hx, hy) * 100))
            for i in range(int((az - 7.5) // 5), int((az + 7.5) // 5) + 1): self.layer[i % NSEC] = cm  # ~15 deg cone around the hit bearing


class Rig:
    def __init__(self, name, world, anchor, tick_dt, lane_table=None, lane_width=3.35):
        self.name, self.sensors, self.anchor = name, [], anchor
        self.envelope = RoadEnvelope(lane_table, lane_width) if lane_table else None
        lib = world.get_blueprint_library()
        try:
            for kind, pos, yaw in RIGS[name]: self.sensors.append(_Sensor(self, kind, pos, yaw, world, anchor, lib, tick_dt))
        except Exception:
            self.destroy(); raise
        self.actors = [s.actor for s in self.sensors]
        inv = {v: k for k, v in BP.items()}; self.counts = {k: 0 for k in BP}
        for a in self.actors: self.counts[inv[a.type_id]] += 1  # measured from the spawned actors' blueprint ids

    def on_tick(self, frame):
        tf = self.anchor.get_transform() if self.envelope else None
        for s in self.sensors: s.update(frame, tf, self.envelope)

    def layers(self):  # per sensor kind, 72 sector minima in cm (for checks / debugging)
        out = {}
        for s in self.sensors:
            out[s.kind] = np.where(out[s.kind] < UNKNOWN, np.minimum(out[s.kind], s.layer), s.layer) if s.kind in out else s.layer.copy()
        return {k: [int(x) for x in v] for k, v in out.items()}

    def sectors_cm(self):
        if not self.sensors: return [CLEAR] * NSEC
        m = np.full(NSEC, UNKNOWN, dtype=np.int64)
        for s in self.sensors: m = np.minimum(m, s.layer)  # UNKNOWN is the largest value, CLEAR (10001) loses to any real return
        return [int(x) for x in m]

    def record(self):
        """The cart's internal perception: 72 bearing slots of {distance cm, height cm, closing speed cm/s}.

        ArduPilot only ever sees the distance column (sectors_cm). Height and closing speed exist for our own
        braking policy and the Prolog rules; they are never sent to the autopilot and never feed the proximity feed.
        Distance is the nearest return in the sector. Height is the tallest point any sensor saw there. Closing speed
        comes from whichever sensor reported the nearest return, and stays V_UNKNOWN where nothing measured it
        (only the radars do), so "unknown" is always distinguishable from "stationary".
        """
        if not self.sensors:
            return {"dist": [CLEAR] * NSEC, "height": [H_UNKNOWN] * NSEC, "closing": [V_UNKNOWN] * NSEC}
        dist = np.full(NSEC, UNKNOWN, dtype=np.int64)
        hgt = np.full(NSEC, H_UNKNOWN, dtype=np.int64)
        vel = np.full(NSEC, V_UNKNOWN, dtype=np.int64)
        for s in self.sensors:
            nearer = s.layer < dist
            vel = np.where(nearer & (s.vel != V_UNKNOWN), s.vel, vel)   # speed follows the nearest return...
            vel = np.where(nearer & (s.vel == V_UNKNOWN), V_UNKNOWN, vel)  # ...and an unmeasured nearer return clears it
            dist = np.where(nearer, s.layer, dist)
            hgt = np.maximum(hgt, s.hgt)
        return {"dist": [int(x) for x in dist], "height": [int(x) for x in hgt], "closing": [int(x) for x in vel]}

    def destroy(self):
        for s in self.sensors:
            try: s.actor.stop(); s.actor.destroy()
            except RuntimeError: pass
        self.sensors = []


def make_rig(name, world, anchor, tick_dt, lane_table=None, lane_width=3.35):
    return Rig(name, world, anchor, tick_dt, lane_table, lane_width)


if __name__ == "__main__":  # self-check of the geometry helpers (no CARLA server needed)
    assert _bin(np.array([6.0]), np.array([0.0]), np.array([1.0]))[0] == 600
    assert _bin(np.array([0.0]), np.array([3.0]), np.array([1.0]))[18] == 300           # 90 deg = right = sector 18
    assert _bin(np.array([-4.0]), np.array([0.01]), np.array([1.0]))[35] == 400          # behind, slightly right: 179.9 deg -> sector 35
    assert (_bin(np.array([6.0, 1.0, 9.0]), np.array([0.0, 0.3, 0.0]), np.array([0.1, 1.0, 2.5])) == UNKNOWN).all()  # ground, body, high
    roof = _bin(np.array([0.6, -1.25, 0.0, 0.0]), np.array([-0.81, 0.3, 0.92, 0.95]), np.array([1.89, 1.89, 1.0, 1.89]))
    assert roof[61] == UNKNOWN and roof[33] == UNKNOWN  # own (skewed) roof corners masked
    assert roof[18] == 92  # obstacle 0.32 m beyond the body side at 1 m height is kept (0.95 m out at roof height is also kept)
    assert np.allclose(_rot(90) @ [1, 0, 0], [0, 1, 0]) and np.allclose(_rot(0, -10) @ [1, 0, 0], [math.cos(math.radians(10)), 0, -math.sin(math.radians(10))])
    # --- three-channel record: distance / height / closing speed ---
    d3, h3, v3 = _bin3(np.array([6.0]), np.array([0.0]), np.array([0.85]))
    assert d3[0] == 600 and h3[0] == 85 and v3[0] == V_UNKNOWN          # no velocity given -> unknown, NOT zero
    d3, h3, v3 = _bin3(np.array([6.0]), np.array([0.0]), np.array([0.85]), np.array([0.0]))
    assert v3[0] == 0 and v3[1] == V_UNKNOWN                            # measured stationary vs never measured
    # two points in one sector: nearest wins the distance and the speed, tallest wins the height
    d3, h3, v3 = _bin3(np.array([6.0, 9.0]), np.array([0.0, 0.0]), np.array([0.85, 1.90]), np.array([1.0, 7.0]))
    assert d3[0] == 600 and h3[0] == 190 and v3[0] == 100
    # the height/footprint filter still applies to all three channels
    d3, h3, v3 = _bin3(np.array([9.0]), np.array([0.0]), np.array([2.5]), np.array([3.0]))
    assert d3[0] == UNKNOWN and h3[0] == H_UNKNOWN and v3[0] == V_UNKNOWN
    # a NaN velocity (clamped sensor artefact) leaves the slot unknown but keeps the distance
    d3, h3, v3 = _bin3(np.array([6.0]), np.array([0.0]), np.array([0.85]), np.array([float("nan")]))
    assert d3[0] == 600 and v3[0] == V_UNKNOWN
    assert _bin(np.array([6.0]), np.array([0.0]), np.array([1.0]))[0] == _bin3(np.array([6.0]), np.array([0.0]), np.array([1.0]))[0][0]
    print("rigs self-check ok", {k: len(v) for k, v in RIGS.items()})
