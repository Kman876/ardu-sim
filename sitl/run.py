"""One episode: ArduPilot Rover SITL drives the CARLA kart through a scenario (see bridge.py, scenarios.py, README.md).

Guest usage (ticks CARLA, so always under the lock):
  flock ~/ardu-sim/carla.lock ~/carla-env/bin/python ~/ardu-sim/sitl/run.py --rig none --scenario clear [--seed N] [--out f.json]
Test-only inputs (not rigs, used by the gate checks):
  --wall-at D        add a fake 60 m wide wall, square to the start heading, D m ahead of the cart centre at start, to the
                     proximity input (max_front_m in the output = furthest reach of the cart footprint along that heading)
  --truth-prox       add the scenario obstacles' true footprints to the proximity input (debug upper bound, NOT a rig)
  --time-limit S     episode limit in sim seconds after AUTO (default 120, the contract value)
  --no-autopilot S   control run: no ArduPilot, tick the kart S sim seconds with neutral controls
Prints ONE JSON line on stdout; progress and ArduPilot STATUSTEXT go to stderr. SITL output: ~/ardu-sim/sitl/last_run/.
"""
import argparse, json, math, os, random, shutil, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.expanduser("~/campus-build"), os.path.expanduser("~/ardu-sim/perception"), os.path.expanduser("~/ardu-sim/learn")]
os.environ.setdefault("MAVLINK20", "1")
import carla
from pymavlink import mavutil
from kart import Kart
import scenarios as S
from scenarios import ray_sectors  # pure geometry, lives with the lane/polygon helpers so it is testable without carla
from bridge import Bridge

AP_BIN = os.path.expanduser("~/ardu-sim/ardupilot/build/sitl/bin/ardurover")
HOME = (18.0185, -76.7440, 150.0)   # arbitrary lat/lon/alt for the NED origin (UTech Kingston)
LSF = 0.011131884502145034          # ArduPilot LOCATION_SCALING_FACTOR, metres per 1e-7 degree
TICK_DT, PROX_DT, SETUP_LIMIT = 0.05, 0.1, 90.0
CART_L, CART_W = 2.385, 1.2
# Proximity range. Must match perception/rigs.py MAX_M/CLEAR: the sentinel is MAX_M*100 + 1 cm, and the
# max_distance declared in OBSTACLE_DISTANCE must match or ArduPilot clips everything beyond it.
PROX_MAX_M, PROX_CLEAR_CM = 100.0, 10001
PARK_V = 0.3         # m/s: a held cart slower than this gets the parking brake
WIDE_HOLD_S = 5.0    # s the wide-thing margin outlives the last sighting: long enough to get alongside it
AUTO, ROVER_MODES = 10, {0: "MANUAL", 4: "HOLD", 10: "AUTO", 11: "RTL", 5: "LOITER", 15: "GUIDED"}


def log(*a): print(*a, file=sys.stderr, flush=True)


def to_latlon_e7(x, y, x0, y0):
    n, e = x - x0, y - y0
    return int(round(HOME[0] * 1e7 + n / LSF)), int(round(HOME[1] * 1e7 + e / (LSF * math.cos(math.radians(HOME[0])))))


class NoneRig:  # used only if perception/rigs.py is missing
    name, counts, actors = "none", {"camera": 0, "ultrasonic": 0, "lidar": 0, "radar": 0}, []
    def on_tick(self, frame): pass
    def sectors_cm(self): return [PROX_CLEAR_CM] * 72
    def destroy(self): pass


def make_rig(name, world, anchor):
    try: import rigs
    except ImportError:
        if name != "none": raise
        return NoneRig()
    try:
        from scenarios import LANE, LANE_WIDTH
        return rigs.make_rig(name, world, anchor, TICK_DT, lane_table=LANE, lane_width=LANE_WIDTH)
    except ImportError:
        return rigs.make_rig(name, world, anchor, TICK_DT)




def wall_poly(x, y, yaw, d):
    """Thin 60 m wide wall square to heading `yaw`, d m ahead of (x, y)."""
    r = math.radians(yaw); fx, fy, rx, ry = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    cx, cy = x + fx * d, y + fy * d
    return [(cx + rx * s + fx * t, cy + ry * s + fy * t) for s, t in ((-30, 0), (30, 0), (30, 0.2), (-30, 0.2))]


def front_along(br, x0, y0, yaw0):
    """Furthest reach of the cart footprint along the start heading, m ahead of the start centre."""
    c, s = math.cos(math.radians(yaw0)), math.sin(math.radians(yaw0))
    return max((px - x0) * c + (py - y0) * s for px, py in S.box(*br.pose(), CART_L, CART_W))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rig", default="none", choices=["none", "A", "B", "C", "D"])
    ap.add_argument("--scenario", default="clear", choices=list(S.SCENARIOS))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out")
    ap.add_argument("--wall-at", type=float)
    ap.add_argument("--no-autopilot", type=float)
    ap.add_argument("--truth-prox", action="store_true")
    ap.add_argument("--trace", help="CSV, one row per tick after AUTO (eval-side truth for analysis; never fed to ArduPilot)")
    ap.add_argument("--time-limit", type=float, default=S.TIME_LIMIT_S)
    ap.add_argument("--kerb", action="store_true",
                    help="inject a MAP-DERIVED virtual wall along the left lane edge into the proximity feed, so "
                         "BendyRuler cannot undertake. Carries no obstacle information; the rigs are untouched.")
    ap.add_argument("--brake", nargs="?", const="base", default=None, choices=["base", "net"],
                    help="braking policy owns speed (DO_CHANGE_SPEED), simple avoidance disabled. "
                         "'base' (default) = learn/base_policy.py deterministic. "
                         "'net' = learn/net.py neural network (requires learn/weights.json).")
    ap.add_argument("--weights", default=os.path.join(HERE, "..", "learn", "weights.json"),
                    help="weights file for --brake net (default learn/weights.json)")
    a = ap.parse_args()
    random.seed(a.seed)  # the sim itself is deterministic; seed is recorded and passed to SITL (SIM noise is off)
    wall0 = time.time(); sc = S.SCENARIOS[a.scenario]
    client = carla.Client("127.0.0.1", 2000); client.set_timeout(60); world = client.get_world()
    S.sweep(world, client)
    subprocess.run(["pkill", "-f", "bin/ardurover --model JSON"], stderr=subprocess.DEVNULL)
    obs, k, rig, br, sitl, mav, trace = [], None, None, None, None, None, None
    res = {"rig": a.rig, "scenario": a.scenario, "seed": a.seed}
    try:
        obs = S.spawn_obstacles(world, a.scenario)  # before Kart: CartBody snapshots prop footprints for collisions
        k = Kart(spawn=S.SPAWN_INDEX, cams=0, fps=round(1 / TICK_DT))
        rig = make_rig(a.rig, k.world, k.car.anchor)
        br = Bridge(k, rig, TICK_DT)
        x0, y0, yaw0 = br.pose(); gx, gy = sc["goal"]  # NB CartBody puts the cart centre 1.6 m ahead of the spawn point
        hulls = [h for _, h in obs]
        fake = ([wall_poly(x0, y0, yaw0, a.wall_at)] if a.wall_at is not None else []) + (hulls if a.truth_prox else [])
        fake += S.kerb_quads() if a.kerb else []   # map-derived lane edge, not a sensed obstacle
        st = dict(min_clear=None, max_front=front_along(br, x0, y0, yaw0), path=0.0, last=(x0, y0), t_auto=None, reason="")

        def account():
            x, y, yaw = br.pose()
            st["path"] += math.hypot(x - st["last"][0], y - st["last"][1]); st["last"] = (x, y)
            st["max_front"] = max(st["max_front"], front_along(br, x0, y0, yaw0))
            if hulls:
                fp = S.box(x, y, yaw, CART_L, CART_W)
                d = min(S.poly_dist(fp, h) for h in hulls); st["min_clear"] = d if st["min_clear"] is None else min(st["min_clear"], d)

        if a.no_autopilot is not None:  # control run: same bridge/world, ArduPilot absent
            while br.t < a.no_autopilot: br.tick_idle(); account()
            st["reason"] = "control"; st["t_auto"] = 0.0
        else:
            run_dir = os.path.join(HERE, "last_run"); shutil.rmtree(run_dir, ignore_errors=True); os.makedirs(run_dir)
            home = "%f,%f,%f,%f" % (HOME + (S.START[2] % 360,))
            defaults = os.path.join(HERE, "rover.parm")
            if a.brake:  # the braking policy owns speed; simple avoidance must not also brake (they disagree)
                extra = os.path.join(run_dir, "brake.parm")
                with open(extra, "w") as f: f.write("AVOID_ENABLE 0\n")
                defaults += "," + extra
                import base_policy
                if a.brake == "net":
                    from net import Net
                    brake_net = Net.load(a.weights)
                    log("loaded neural braking policy (%d params)" % brake_net.n_params)
                else:
                    ratchet = base_policy.Ratchet()
                blocked = base_policy.BlockedLane()  # full stop short of a blocked lane, both policies
            cmd = [AP_BIN, "--model", "JSON", "--speedup", "100", "--rate", str(round(1 / 0.005)), "--home", home,
                   "--defaults", defaults, "-w", "-I0"]
            br.live = False  # no world ticks while ArduPilot boots/arms (set True at AUTO)
            sitl = subprocess.Popen(cmd, cwd=run_dir, stdout=open(os.path.join(run_dir, "sitl.out"), "w"), stderr=subprocess.STDOUT)
            for _ in range(60):
                try: mav = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255, retries=0); break
                except Exception: time.sleep(0.5)
            if mav is None: raise RuntimeError("no MAVLink on tcp 5760")
            mission = [to_latlon_e7(x0, y0, x0, y0)] + [to_latlon_e7(x, y, x0, y0) for x, y in sc["mission"]]
            route = [(x0, y0)] + list(sc["mission"]); wp = 1
            armed = uploaded = False; mode = None; reached_seq = -1; next_prox = 0.0; next_try = 2.0; stext = []; next_log = 0.0
            tgt = (1, 1); sec, rec = [65535] * 72, None; last_speed = -1.0; pstate = ""
            trace = open(a.trace, "w") if a.trace else None
            if trace: trace.write("t,x,y,yaw,v,throttle,steer,brake,along,lateral,clearance,sectors,heights,closing\n")
            while True:
                if not br.step(): raise RuntimeError("lockstep timeout: ArduPilot stopped sending servo packets")
                account()
                while True:
                    m = mav.recv_match(blocking=False)
                    if m is None: break
                    ty = m.get_type()
                    if ty == "HEARTBEAT" and m.get_srcComponent() == 1 and m.type != mavutil.mavlink.MAV_TYPE_GCS:
                        armed = bool(m.base_mode & 128); mode = m.custom_mode; tgt = (m.get_srcSystem(), 1)
                    elif ty == "STATUSTEXT":
                        stext.append("%.1f %s" % (br.t, m.text)); log("AP %.1fs: %s" % (br.t, m.text))
                    elif ty in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                        lat, lon = mission[m.seq]
                        mav.mav.mission_item_int_send(*tgt, m.seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                                      mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1, 0, 0, 0, 0, lat, lon, 0)
                    elif ty == "MISSION_ACK" and m.type == 0 and not uploaded:
                        uploaded = True; log("mission uploaded (%d items) at %.1fs" % (len(mission), br.t))
                    elif ty == "MISSION_ITEM_REACHED": reached_seq = max(reached_seq, m.seq)
                if br.t >= next_prox:  # rig (+ test wall) -> OBSTACLE_DISTANCE, body FRD, 72 x 5 deg
                    next_prox += PROX_DT
                    rec = rig.record() if hasattr(rig, "record") else None
                    sec = rec["dist"] if rec else rig.sectors_cm()
                    if fake: sec = [min(s, w) for s, w in zip(sec, ray_sectors(*br.pose(), fake, PROX_MAX_M, PROX_CLEAR_CM))]
                    margin_scale, wide = 0.0, None
                    if a.brake and rec is not None and st["t_auto"] is not None:
                        if a.brake == "net":
                            want, margin_scale = brake_net.decide(rec, br.car.v)
                            pstate = "net ms=%.2f" % margin_scale
                        else:
                            want, pstate = ratchet.target_speed(rec, br.car.v, br.t)
                        wide = base_policy.lane_blocked(rec, br.car.v)
                        if wide: st["wide_until"] = br.t + WIDE_HOLD_S
                        cap, why = blocked.cap(rec, br.car.v)
                        if cap is not None and cap < want: want, pstate = cap, pstate + " " + why
                        # Rover rejects DO_CHANGE_SPEED below 0.05 m/s (AR_WPNAV_SPEED_MIN) and keeps the last speed,
                        # and HOLD only cuts throttle (the cart coasts), so a full stop is LOITER (5), which brakes to its
                        # stopping point and holds it; resuming is AUTO (the mission resumes where it was).
                        if blocked.stopped != st.get("held", False):
                            st["held"] = blocked.stopped; log("blocked lane: %s at v=%.2f" % ("LOITER" if st["held"] else "resume AUTO", br.car.v))
                        br.park = blocked.stopped and br.car.v < PARK_V
                        if st.get("held") and mode == AUTO: mav.mav.command_long_send(*tgt, 176, 0, 1, 5, 0, 0, 0, 0, 0)
                        elif not st.get("held") and mode == 5: mav.mav.command_long_send(*tgt, 176, 0, 1, AUTO, 0, 0, 0, 0, 0)
                        if abs(want - last_speed) > 0.05:
                            mav.mav.command_long_send(*tgt, 178, 0, 0, want, -1, 0, 0, 0, 0)
                            last_speed = want
                            log("policy %s -> %.2f m/s at v=%.2f" % (pstate, want, br.car.v))
                    # margin_scale [0,1] → effective OA_MARGIN_MAX: lerp from 1.92 down to 0.6
                    MARGIN_HI, MARGIN_LO = 1.92, 0.60
                    eff_margin = MARGIN_HI - margin_scale * (MARGIN_HI - MARGIN_LO)
                    if br.t < st.get("wide_until", 0.0):  # the net may ask for 0.66 m from the cart CENTRE = 0.06 m beside a car
                        eff_margin = max(eff_margin, base_policy.C["cart_half"] + base_policy.C["tight_gap"])
                    if abs(eff_margin - st.get("last_margin", MARGIN_HI)) > 0.05:
                        for pname in [b"OA_MARGIN_MAX\x00\x00\x00", b"AVOID_MARGIN\x00\x00\x00\x00"]:
                            mav.mav.param_set_send(tgt[0], tgt[1], pname, eff_margin, 9)
                        st["last_margin"] = eff_margin
                        log("margin -> %.2f (ms=%.2f)" % (eff_margin, margin_scale))
                    if st["t_auto"] is not None:
                        wp = max(wp, reached_seq + 1); nxt = S.next_wp(br.pose()[:2], route, wp, wide and wide[0])
                        if nxt > wp:
                            log("waypoint %d -> %d (%s)" % (wp, nxt, "short of a wide thing" if wide else "passed wide"))
                            wp = nxt; mav.mav.command_long_send(*tgt, 224, 0, wp, 0, 0, 0, 0, 0, 0)  # DO_SET_MISSION_CURRENT
                    mav.mav.obstacle_distance_send(int(br.t * 1e6), 0, sec, 5, 20, int(PROX_MAX_M * 100), 5.0, 0.0, mavutil.mavlink.MAV_FRAME_BODY_FRD)
                if st["t_auto"] is None and br.t >= next_try:  # setup: mission, arm, AUTO (retried every 2 s sim)
                    next_try = br.t + 2.0
                    if not uploaded: mav.mav.mission_count_send(*tgt, len(mission), 0)
                    elif not armed: mav.mav.command_long_send(*tgt, 400, 0, 1, 0, 0, 0, 0, 0, 0)
                    elif mode != AUTO: mav.mav.command_long_send(*tgt, 176, 0, 1, AUTO, 0, 0, 0, 0, 0)
                    if br.t > SETUP_LIMIT: raise RuntimeError("setup failed (uploaded=%s armed=%s mode=%s): %s" % (uploaded, armed, mode, stext[-5:]))
                if st["t_auto"] is None and armed and mode == AUTO:
                    st["t_auto"] = br.t; br.live = True; st["path"] = 0.0; st["last"] = br.pose()[:2]; log("AUTO at %.1fs sim, %.1fs wall" % (br.t, time.time() - wall0))
                if st["t_auto"] is not None:
                    x, y, _ = br.pose()
                    if trace:
                        yaw_t = br.pose()[2]
                        a0 = S.lane_frame(x, y, 0)[0]; d0 = min(S.LANE, key=lambda d: abs(d - a0))  # nearest stored lane sample
                        along, lat = S.lane_frame(x, y, d0)
                        clr = min((S.poly_dist(S.box(x, y, yaw_t, CART_L, CART_W), h) for h in hulls), default=-1)
                        trace.write("%.2f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%s,%s,%s\n" % (br.t - st["t_auto"], x, y, yaw_t, br.car.v, *br.cmd, d0 + along, lat, clr, ";".join(map(str, sec)),
                            ";".join(map(str, rec["height"])) if rec else "", ";".join(map(str, rec["closing"])) if rec else ""))
                    if br.t >= next_log:
                        next_log = br.t + 5.0
                        near = min(range(72), key=lambda i: sec[i])
                        log("t=%.1f dist_goal=%.1f v=%.2f front=%.2f cmd=%s nearest sector %d deg = %d cm" % (br.t - st["t_auto"], math.hypot(x - gx, y - gy), br.car.v, front_along(br, x0, y0, yaw0), tuple(round(c, 2) for c in br.cmd), near * 5, sec[near]))
                    if math.hypot(x - gx, y - gy) <= 2.0: st["reason"] = "goal"; break
                    if reached_seq >= len(mission) - 1: st["reason"] = "mission complete"; break
                    if br.collisions: st["reason"] = "collision"; break
                    if br.t - st["t_auto"] >= a.time_limit: st["reason"] = "time limit"; break
                    if mode is not None and mode != AUTO and not (mode == 5 and st.get("held") is not None): st["reason"] = "left AUTO (%s)" % ROVER_MODES.get(mode, mode); break
        x, y, _ = br.pose(); sim = br.t - st["t_auto"]; wall = time.time() - wall0
        fd = math.hypot(x - gx, y - gy)
        res.update(reached=fd <= 3.0 and br.collisions == 0, collisions=br.collisions,
                   min_clearance_m=None if st["min_clear"] is None else round(st["min_clear"], 3),
                   sim_seconds=round(sim, 2), wall_seconds=round(wall, 1),
                   avg_speed_kmh=round(st["path"] / sim * 3.6, 2) if sim > 0 else 0.0,
                   final_dist_to_goal_m=round(fd, 2), ticks_per_s=round(br.ticks / wall, 1),
                   peak_speed_kmh=round(br.peak_ms * 3.6, 2), dist_from_start_m=round(math.hypot(x - x0, y - y0), 2),
                   max_front_m=round(st["max_front"], 2), end_reason=st["reason"], rig_counts=getattr(rig, "counts", {}))
    finally:
        if trace: trace.close()
        if mav is not None: mav.close()
        if sitl is not None:
            sitl.terminate()
            try: sitl.wait(5)
            except subprocess.TimeoutExpired: sitl.kill()
        if br is not None: br.close()
        if rig is not None: rig.destroy()
        if k is not None: k.close()
        for actor, _ in obs: actor.destroy()
    line = json.dumps(res)
    if a.out:
        with open(a.out, "w") as f: f.write(line + "\n")
    print(line, flush=True)


if __name__ == "__main__":
    main()
