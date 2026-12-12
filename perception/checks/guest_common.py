"""Guest-side helpers for the perception checks (imported by the probe that common.py sends through vmssh).
Test pose: the lane 35 m along from cart spawn 0 (x=-30.5 y=280.9 yaw 9.6), an open straight with no props within 25 m.
The box is placed with ground truth here (that is the test), the rig under test never sees these numbers."""
import json, math, os, sys, time
H = os.path.expanduser("~")
sys.path[:0] = [H + "/ardu-sim/perception", H + "/campus-build"]
import carla
from kart import Kart
from cart_body import REAR_X
from rigs import make_rig

ALONG, BOX = 35.0, "static.prop.box03"


def setup():
    k = Kart(cams=0, spawn=0)
    try:
        sweep(k.world)
        t = k.world.get_map().get_waypoint(k.world.get_map().get_spawn_points()[0].location).next(ALONG)[0].transform
        k.pose = (t.location.x, t.location.y, t.rotation.yaw); place(k)
    except Exception:
        k.close(); raise
    return k


def place(k):  # put the cart (stopped) back on the test pose
    c = k.car; c.th = math.radians(k.pose[2]); c.v = 0.0
    c.rx, c.ry = k.pose[0] + REAR_X * math.cos(c.th), k.pose[1] + REAR_X * math.sin(c.th); c._place()
    k.world.tick()


def sweep(world):
    for a in world.get_actors():
        if a.attributes.get("role_name") == "ardusim_obstacle": a.destroy()


def spawn_box(k, fwd_face, right=0.0, behind=False):
    """Box whose near face is `fwd_face` m from the cart centre, straight ahead (or behind), `right` m lateral. Returns (actor, info)."""
    w = k.world; b = w.get_blueprint_library().find(BOX); b.set_attribute("role_name", "ardusim_obstacle")
    x, y, yaw = k.pose; th = math.radians(yaw); sgn = -1 if behind else 1
    a = w.spawn_actor(b, carla.Transform(carla.Location(x, y, 100), carla.Rotation(yaw=yaw)))  # parked high while sizing
    ex = a.bounding_box.extent; d = sgn * (fwd_face + ex.x) - a.bounding_box.location.x
    px, py = x + d * math.cos(th) - right * math.sin(th), y + d * math.sin(th) + right * math.cos(th)
    gz = w.get_map().get_waypoint(carla.Location(px, py, 0), project_to_road=True).transform.location.z
    a.set_transform(carla.Transform(carla.Location(px, py, gz - a.bounding_box.location.z + ex.z), carla.Rotation(yaw=yaw)))
    w.tick()
    return a, {"box": BOX, "extent": [round(ex.x, 3), round(ex.y, 3), round(ex.z, 3)], "near_face_m": fwd_face, "right_m": right}


def run(k, name, ticks=12, throttle=0.0):
    """Spawn rig `name`, step the kart `ticks` times (braked, or driving at `throttle`), return sectors, layers, counts, ticks/s."""
    rig = make_rig(name, k.world, k.car.anchor, k.dt)
    try:
        t0 = time.time()
        for _ in range(ticks):
            k.step(throttle, 0.0, 0.0 if throttle else 1.0); rig.on_tick(k.world.get_snapshot().frame)
        dt = time.time() - t0
        return {"rig": name, "sectors": rig.sectors_cm(), "layers": rig.layers(), "counts": rig.counts, "ticks_per_s": ticks / dt,
                "moved_m": round(math.hypot(k.car.centre()[0] - k.pose[0], k.car.centre()[1] - k.pose[1]), 2)}
    finally:
        rig.destroy(); k.world.tick()


def emit(obj): print("RESULT " + json.dumps(obj), flush=True)
