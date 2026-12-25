"""Obstacle scenarios on one straight campus road (shared by sitl/, perception/ and eval/).

LEFT-HAND DRIVE (Jamaica): the cart keeps left, the kerb is on its LEFT and the lane on its RIGHT is oncoming.
Overtaking is therefore to the right; crossing left onto the kerb is always a failure.
Road: CARLA spawn point 73 (x=-32.06 y=289.78 yaw=-169.42), driving lane -1 of roads 1258 -> 1729 -> 1259, westbound.
The map has no two-way road (all 132 spawn points probed), so the oncoming lane is simulated: lane -2 on the right is a
3.35 m driving lane that OpenDRIVE calls same-direction, and we drive our own traffic down it the other way. Nothing on
the map enforces lane direction. From spawn 73 the lane is straight for 140 m (heading -168.6..-169.4 deg), lane width
3.35 m, NO driving lane on the left (kerb/sidewalk), and no existing prop within 8 m of the lane centre over the stretch.
Previous road (spawn 2, lane -2 of 1257 -> 1258 -> 1259) was right-hand drive: sibling lane left, sidewalk right. Baseline
runs recorded on it are reference only; see .vibe-wise/progress.md.
Values below were measured with the CARLA map (see verify()); they are frozen so the host can import this without carla.
Lateral offset: + = right of the lane centre (CARLA y-right convention), metres. So + = towards oncoming, - = towards kerb.
NB: Kart(spawn=73) puts the cart CENTRE 1.6 m ahead of the spawn point (CartBody init places the rear axle 0.8 m ahead of the
spawn instead of 0.8 m behind), so obstacles/goal are 1.6 m closer to the cart than the distances below; the goal is
98.4 m from the cart's start. Distances here are from the spawn point.
"""
import math

SPAWN_INDEX = 73
START = (-32.06, 289.78, -169.42)  # x, y, yaw deg (cart centre at spawn)
LANE_WIDTH = 3.35
DRIVE_SIDE = "left"                 # left-hand drive: kerb on the left (no driving lane), oncoming lane on the right
# distance along the lane (m) -> lane-centre (x, y, yaw deg), from map waypoints walked in 1 m steps.
# The measured samples are at 10 m intervals (plus 57, 65). 5 m midpoints are linearly interpolated
# (the road is straight to within 0.4 deg) so the mission can place dense waypoints every 5 m.
_LANE_MEASURED = {0: (-32.06, 289.78, -169.42), 10: (-41.89, 287.94, -169.42), 20: (-51.71, 286.11, -169.42),
                  30: (-61.54, 284.27, -169.42), 40: (-71.37, 282.43, -169.42), 50: (-81.20, 280.60, -169.42),
                  57: (-88.09, 279.31, -169.42), 60: (-91.03, 278.76, -169.42), 65: (-95.95, 277.84, -169.43),
                  70: (-100.85, 276.91, -169.04), 80: (-110.67, 275.00, -168.99), 90: (-120.48, 273.09, -168.99),
                  100: (-130.30, 271.18, -168.99), 110: (-140.11, 269.27, -168.99), 120: (-149.93, 267.36, -168.99)}


def _fill_lane(measured):
    """Add interpolated 5 m samples between the measured points."""
    out = dict(measured)
    keys = sorted(measured)
    for i in range(len(keys) - 1):
        d1, d2 = keys[i], keys[i + 1]
        for d in range(d1 + 5, d2, 5):                     # only the 5 m midpoints not already present
            t = (d - d1) / (d2 - d1)
            x1, y1, yaw1 = measured[d1]; x2, y2, yaw2 = measured[d2]
            out[d] = (round(x1 + t * (x2 - x1), 2), round(y1 + t * (y2 - y1), 2), round(yaw1 + t * (yaw2 - yaw1), 2))
    return out


LANE = _fill_lane(_LANE_MEASURED)
OBSTACLE_BP = "static.prop.trashcan01"  # 0.64 x 0.57 x 0.85 m; placed with its 0.64 m side across the lane
CAR_BP = "vehicle.lincoln.mkz_2020"     # parked car: ~1.9 m across, far too wide to pass inside the lane
# A trash can (0.64 m) can almost be squeezed past inside our own lane, so it never forces the oncoming-lane
# decision. A parked car does: 1.9 m of car plus 1.2 m of cart plus the 0.5 m gap does not fit in 3.35 m.
# It is also 1.5 m tall, so the roof LiDAR sees it far further out than the 0.85 m can.
ROLE = "ardusim_obstacle"
GOAL_DIST = 100
_MISSION_CLEARANCE = 5     # skip a waypoint within this many metres of any obstacle (> WP_RADIUS 2 m)


def _mission_dists(obs):
    """Original Phase 1 waypoints that worked: 30, 57, 80, GOAL_DIST, skipping near obstacles."""
    obs_dists = [_obs(o)[0] for o in obs]
    dists = [d for d in (30, 57, 80) if all(abs(d - od) >= _MISSION_CLEARANCE for od in obs_dists)]
    if GOAL_DIST not in dists:
        dists.append(GOAL_DIST)
    return tuple(dists)
TIME_LIMIT_S = 120.0
MIN_PASSAGE_M = 2.0


def lane_point(d, lateral=0.0):
    """(x, y, yaw_deg) at frozen distance d along the lane, shifted `lateral` m to the right."""
    x, y, yaw = LANE[d]; r = math.radians(yaw)
    return x - math.sin(r) * lateral, y + math.cos(r) * lateral, yaw


# name -> list of (distance along lane, lateral offset[, blueprint]). Blueprint defaults to the trash can.
# The car is parked along the lane, so it keeps the lane's heading; props are turned across it (+90 deg).
OBSTACLES = {"clear": [], "single": [(50, 0.0)], "chicane": [(40, 0.8), (65, -0.8)],
             "parked_car": [(50, -0.70, CAR_BP)],
             "car_then_can": [(40, -0.70, CAR_BP), (70, 0.0)]}


def _obs(o):
    """(distance, lateral, blueprint) from a 2- or 3-tuple entry."""
    return (o[0], o[1], o[2] if len(o) > 2 else OBSTACLE_BP)


def _yaw_for(bp, d):
    """Props sit across the lane; vehicles sit along it."""
    return lane_point(d)[2] + (0.0 if bp.startswith("vehicle.") else 90.0)


SCENARIOS = {n: {"obstacles": [(bp,) + lane_point(d, lat)[:2] + (_yaw_for(bp, d),)
                               for d, lat, bp in map(_obs, obs)],
                 "mission": [lane_point(d)[:2] for d in _mission_dists(obs)],
                 "goal": lane_point(GOAL_DIST)[:2],
                 "start": START}
             for n, obs in OBSTACLES.items()}


# ---------- 2D geometry (CARLA x/y metres) ----------
def box(cx, cy, yaw_deg, length, width):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(cx + x * c - y * s, cy + x * s + y * c) for x, y in ((length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2), (-length / 2, width / 2))]


def _seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]; L2 = ax * ax + ay * ay
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _inside(p, poly):  # convex polygon, either winding
    sg = [(b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) for a, b in zip(poly, poly[1:] + poly[:1])]
    return all(v >= 0 for v in sg) or all(v <= 0 for v in sg)


def poly_dist(a, b):
    """Distance between two convex polygons, 0 if they overlap."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b): return 0.0
    d = min(_seg_dist(p, q0, q1) for p in a for q0, q1 in zip(b, b[1:] + b[:1]))
    d = min(d, min(_seg_dist(p, q0, q1) for p in b for q0, q1 in zip(a, a[1:] + a[:1])))
    # edge crossings without a vertex inside (two thin rectangles in a cross)
    return 0.0 if d > 0 and _cross(a, b) else d


def _cross(a, b):
    def isect(p1, p2, p3, p4):
        d = lambda o, p, q: (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
        return d(p1, p2, p3) * d(p1, p2, p4) < 0 and d(p3, p4, p1) * d(p3, p4, p2) < 0
    return any(isect(p, q, r, s) for p, q in zip(a, a[1:] + a[:1]) for r, s in zip(b, b[1:] + b[:1]))


def ray_sectors(x, y, yaw_deg, polys, rmax=100.0, clear=10001):
    """72 x 5 deg sectors (clockwise from heading): nearest polygon edge hit by the sector's centre ray, cm (clear = clear)."""
    out = []
    for i in range(72):
        a = math.radians(yaw_deg + 5 * i + 2.5); dx, dy = math.cos(a), math.sin(a); best = rmax + 1
        for P in polys:
            for (x1, y1), (x2, y2) in zip(P, P[1:] + P[:1]):
                ex, ey = x2 - x1, y2 - y1; den = dx * ey - dy * ex
                if abs(den) < 1e-9: continue
                t = ((x1 - x) * ey - (y1 - y) * ex) / den; u = ((x1 - x) * dy - (y1 - y) * dx) / den
                if t > 0 and 0 <= u <= 1: best = min(best, t)
        out.append(clear if best > rmax else max(1, int(best * 100)))
    return out


def kerb_quads(thick=0.5, side=-1):
    """Virtual wall along a lane edge, as convex quads between consecutive LANE samples.

    MAP-DERIVED, NOT SENSED. This is the kerb the cart already knows about from its route, injected into
    ArduPilot's proximity feed so BendyRuler cannot plan a path through it. Without it BendyRuler picks the
    cheapest deviation around an obstacle, which on a left-hand-drive road means undertaking: measured
    2026-11-20, the cart passed a can at +0.80 m by going to -0.98 m, a 0.6 m move instead of a 2.2 m one.
    It carries no information about obstacles and reads nothing from the world; it is the lane edge and
    nothing else. The perception rigs are untouched and the CONTRACT rule stands.

    side -1 = our kerb (left), +1 = the far edge of the oncoming lane.
    """
    off = side * LANE_WIDTH / 2
    ds = sorted(LANE)
    out = []
    for d0, d1 in zip(ds, ds[1:]):
        a = lane_point(d0, off)[:2]
        b = lane_point(d1, off)[:2]
        c = lane_point(d1, off + side * thick)[:2]
        e = lane_point(d0, off + side * thick)[:2]
        out.append([a, b, c, e])
    return out


def next_wp(pos, pts, cur, blocked_rng=None):
    """Index of the mission point to steer for, given the route `pts` (start first) and the current index.

    A point the cart has gone past counts as done even if it went by outside WP_RADIUS; otherwise ArduPilot turns
    round for it (rig D parked_car s1 looped back into the car it had just cleared). With `blocked_rng`, points short
    of a wide thing that far ahead are done too: BendyRuler only looks as far as its destination, so a waypoint in
    front of the thing hides it until there is no room left to steer. Route and own pose only; never skips the goal.
    """
    while cur < len(pts) - 1:
        (ax, ay), (bx, by) = pts[cur - 1], pts[cur]
        to_go = ((bx - pos[0]) * (bx - ax) + (by - pos[1]) * (by - ay)) / math.hypot(bx - ax, by - ay)
        if to_go > (blocked_rng or 0.0): break
        cur += 1
    return cur


def lane_frame(px, py, d=0):
    """(along, lateral) of a point relative to lane point d (lateral + = right)."""
    x, y, yaw = LANE[d]; r = math.radians(yaw)
    return (px - x) * math.cos(r) + (py - y) * math.sin(r), -(px - x) * math.sin(r) + (py - y) * math.cos(r)


# ---------- CARLA side (guest only) ----------
def sweep(world, client):
    import carla
    ids = [a.id for p in ("static.prop.*", "vehicle.*")
           for a in world.get_actors().filter(p) if a.attributes.get("role_name") == ROLE]
    client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids]); return len(ids)


def spawn_obstacles(world, scenario):
    """Spawn the scenario's props (call BEFORE Kart(): CartBody snapshots prop footprints at creation). Returns
    [(actor, footprint hull)]; destroy with sweep() or actor.destroy()."""
    import carla
    lib = world.get_blueprint_library(); out = []
    for bp, x, y, yaw in SCENARIOS[scenario]["obstacles"]:
        b = lib.find(bp); b.set_attribute("role_name", ROLE)
        z = 0.1 if bp.startswith("vehicle.") else 0.0   # vehicles spawn slightly high or they clip the road
        tf = carla.Transform(carla.Location(x, y, z), carla.Rotation(yaw=yaw)); a = world.spawn_actor(b, tf)
        if bp.startswith("vehicle."):
            a.set_simulate_physics(False)   # a PARKED car: it must not roll, settle or be shoved
        out.append((a, footprint(a, tf)))  # spawn transform: get_transform() is stale until the next tick
    return out


def footprint(actor, tf=None):
    v = actor.bounding_box.get_world_vertices(tf or actor.get_transform())
    from cart_body import _hull  # same hull the cart's collision test uses
    return _hull([(round(t.x, 3), round(t.y, 3)) for t in v])


def verify(world, client):
    """Re-measure the lane with map waypoints and check every obstacle leaves >= 2.0 m of driving-lane passage.
    Returns a list of problems (empty = OK)."""
    import carla
    m = world.get_map(); bad = []
    t = m.get_spawn_points()[SPAWN_INDEX]; cur = m.get_waypoint(t.location); d = 0
    if abs(t.location.x - START[0]) > 0.05 or abs(t.location.y - START[1]) > 0.05: bad.append("spawn moved %s" % t.location)
    while d <= GOAL_DIST + 20:
        if d in LANE:
            L = cur.transform.location; x, y, yaw = LANE[d]
            if math.hypot(L.x - x, L.y - y) > 0.1 or abs((cur.transform.rotation.yaw - yaw + 180) % 360 - 180) > 0.2: bad.append("lane point %d moved" % d)
            if cur.lane_type != carla.LaneType.Driving or abs(cur.lane_width - LANE_WIDTH) > 0.05: bad.append("lane at %d not a 3.35 m driving lane" % d)
            # LHD layout: oncoming lane on the right, kerb (no driving lane) on the left
            rgt, lft = cur.get_right_lane(), cur.get_left_lane()
            if not (rgt and rgt.lane_type == carla.LaneType.Driving and abs(rgt.lane_width - LANE_WIDTH) < 0.05):
                bad.append("no 3.35 m driving lane on the right at %d" % d)
            if lft and lft.lane_type == carla.LaneType.Driving: bad.append("driving lane on the LEFT at %d (not LHD kerbside)" % d)
        y0 = cur.transform.rotation.yaw
        cur = min(cur.next(1.0), key=lambda w: abs((w.transform.rotation.yaw - y0 + 180) % 360 - 180)); d += 1
    props = [(a, footprint(a)) for a in world.get_actors().filter("static.prop.*") if a.attributes.get("role_name") not in ("cartbody", ROLE)]
    for p, h in props:  # nothing pre-existing in the two driving lanes over the stretch
        for px, py in h:
            al, lat = lane_frame(px, py)
            if -5 < al < GOAL_DIST + 10 and -LANE_WIDTH / 2 - 0.5 < lat < LANE_WIDTH * 1.5 + 0.5: bad.append("prop %s in the lanes" % p.type_id); break
    for name in SCENARIOS:
        obs = spawn_obstacles(world, name)
        try:
            for (a, h), (d, lat, _bp) in zip(obs, map(_obs, OBSTACLES[name])):
                lats = [lane_frame(px, py, d)[1] for px, py in h]
                kerb_edge, far_edge = -LANE_WIDTH / 2, LANE_WIDTH / 2 + LANE_WIDTH  # LHD: kerb left, oncoming lane right
                passage = max(min(lats) - kerb_edge, far_edge - max(lats))
                inlane = max(min(lats) + LANE_WIDTH / 2, LANE_WIDTH / 2 - max(lats))
                e = a.bounding_box.extent
                print("verify %s: %s at %d m lateral %+.2f footprint across %.2f m, height %.2f m, passage %.2f m (own lane only %.2f m)" % (
                    name, a.type_id, d, lat, max(lats) - min(lats), 2 * e.z, passage, inlane))
                if passage < MIN_PASSAGE_M: bad.append("%s obstacle at %d: passage %.2f < 2.0" % (name, d, passage))
                if max(lats) - min(lats) < 0.6 or 2 * e.z < 0.8: bad.append("%s obstacle too small" % name)
        finally:
            for a, _ in obs: a.destroy()
    return bad


def geometry_check():
    """Pure-geometry self-check: no CARLA, runs anywhere. Returns a list of problems."""
    bad = []
    for n, obs in OBSTACLES.items():
        for d, _lat, _bp in map(_obs, obs):
            if d not in LANE: bad.append("%s: no lane sample at %d m" % (n, d))
    for n2, obs2 in OBSTACLES.items():
        for d in _mission_dists(obs2):
            if d not in LANE: bad.append("%s: no lane sample at mission %d m" % (n2, d))
    q = kerb_quads()
    if len(q) != len(LANE) - 1: bad.append("kerb has %d quads for %d lane samples" % (len(q), len(LANE)))
    x, y, yaw = lane_point(0)
    s = ray_sectors(x, y, yaw, q)
    if abs(s[54] - round(LANE_WIDTH / 2 * 100)) > 12: bad.append("kerb not at the left lane edge: %d cm" % s[54])
    if s[18] != 10001 or s[0] != 10001: bad.append("kerb blocks the right/ahead: %d %d" % (s[18], s[0]))
    x2, y2, _ = lane_point(0, -1.0)                       # drifting left must close the gap, metre for metre
    s2 = ray_sectors(x2, y2, yaw, q)
    if abs(s2[54] - (s[54] - 100)) > 12: bad.append("kerb does not track the cart: %d cm" % s2[54])
    pts = [(0, 0), (30, 0), (57, 0), (100, 0)]
    if next_wp((29, 0), pts, 1) != 1 or next_wp((31, 0), pts, 1) != 2: bad.append("next_wp: a point must count as done once passed")
    if next_wp((58, 3.8), pts, 2) != 3: bad.append("next_wp: a point passed wide must still count as done")
    if next_wp((24, 0), pts, 1, 13.5) != 2: bad.append("next_wp: a point short of a blocker must be skipped")
    if next_wp((34, 0), pts, 2, 13.5) != 2: bad.append("next_wp: a point beyond the blocker must be kept")
    if next_wp((120, 0), pts, 3, 50) != 3: bad.append("next_wp: the goal must never be skipped")
    return bad


if __name__ == "__main__":  # guest: flock ~/ardu-sim/carla.lock ~/carla-env/bin/python scenarios.py
    import sys, os
    g = geometry_check()
    print("geometry check ok" if not g else "GEOMETRY PROBLEMS: %s" % g)
    if g: sys.exit(1)
    if "--geom" in sys.argv: sys.exit(0)                  # host: skip everything that needs CARLA
    sys.path.append(os.path.expanduser("~/campus-build"))
    import carla
    cl = carla.Client("127.0.0.1", 2000); cl.set_timeout(60); w = cl.get_world()
    problems = verify(w, cl)
    print("SCENARIOS OK" if not problems else "SCENARIO PROBLEMS: %s" % problems)
    sys.exit(1 if problems else 0)
