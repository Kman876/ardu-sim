"""Hug metrics from run.py --trace CSVs: how each obstacle was passed (host venv, no CARLA needed).

Usage: ~/cart-asset/venv/bin/python eval/hug_metrics.py traces/*.csv   (file name: <rig>_<scenario>_s<seed>.csv)
Lateral is metres right of the lane centre (+ = right). Per obstacle, the "pass" is the tick where the cart centre is level
with the obstacle (closest along-lane distance). Arithmetic used:
  gap_m        = |lat_pass - obs_lat| - CART_HALF - OBS_HALF   (side gap between cart side and obstacle side, straight-cart approx)
  far_side_m   = how far the cart centre went past the lane centre AWAY from the obstacle within +/-WINDOW m of it
  onto_kerb_m  = how far the cart's LEFT side crossed the left (kerb) lane edge -- always a failure on an LHD road
  into_oncoming_m = how far the cart's RIGHT side crossed into the oncoming lane -- permitted during an overtake, measured
  clearance_m  = true footprint distance (polygon) at the pass, from the trace
"""
import csv, json, os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sitl"))
import scenarios as S

CART_HALF, OBS_HALF, LANE_HALF, WINDOW = 0.60, 0.32, S.LANE_WIDTH / 2, 8.0
SPAWN_SHIFT = 1.6  # scenarios.py NB: obstacles sit 1.6 m closer to the cart centre than their nominal distance


def obstacle_metrics(rows, d, obs_lat):
    along_obs = d - SPAWN_SHIFT
    win = [r for r in rows if abs(r["along"] - along_obs) <= WINDOW]
    if not win: return {"obstacle_m": d, "obs_lat": obs_lat, "reached": False}
    p = min(win, key=lambda r: abs(r["along"] - along_obs))
    side = 1 if p["lateral"] > obs_lat else -1          # +1 = passed on the obstacle's right
    # the "far side" is the side of the lane centre opposite the obstacle; for a centred obstacle it is the side passed on
    far_sign = side if obs_lat == 0 else (1 if obs_lat < 0 else -1)
    return {"obstacle_m": d, "obs_lat": obs_lat, "reached": abs(p["along"] - along_obs) < 1.0,
            "lat_pass": round(p["lateral"], 2), "side": "right" if side > 0 else "left",
            "gap_m": round(abs(p["lateral"] - obs_lat) - CART_HALF - OBS_HALF, 2),
            "clearance_m": round(p["clearance"], 2),
            "far_side_m": round(max(0.0, max(far_sign * r["lateral"] for r in win)), 2),
            "onto_kerb_m": round(max(0.0, max(-r["lateral"] - LANE_HALF + CART_HALF for r in win)), 2),
            "into_oncoming_m": round(max(0.0, max(r["lateral"] - LANE_HALF + CART_HALF for r in win)), 2),
            "peak_steer": round(max(abs(r["steer"]) for r in win), 2)}


def run_metrics(path):
    m = re.match(r"(\w+?)_(\w+)_s(\d+)\.csv$", os.path.basename(path))
    rig, sc, seed = m.group(1), m.group(2), int(m.group(3))
    with open(path) as f:
        rows = [{k: float(v) for k, v in r.items() if k not in ("sectors", "heights", "closing")} for r in csv.DictReader(f)]
    return {"rig": rig, "scenario": sc, "seed": seed, "ticks": len(rows),
            # S._obs normalises the obstacle tuple, which carries an optional blueprint
            "obstacles": [obstacle_metrics(rows, d, lat) for d, lat, _bp in map(S._obs, S.OBSTACLES[sc])]}


if __name__ == "__main__":
    if len(sys.argv) == 1:  # self-check on a synthetic trace: straight at lat -1.2 past a centred obstacle at 50 m
        import tempfile
        with tempfile.TemporaryDirectory() as t:
            p = os.path.join(t, "X_single_s0.csv")
            with open(p, "w") as f:
                f.write("t,x,y,yaw,v,throttle,steer,brake,along,lateral,clearance,sectors\n")
                for i in range(100): f.write("%d,0,0,0,1,0,0.1,0,%d,-1.2,0.3,\n" % (i, i))
            o = run_metrics(p)["obstacles"][0]
        # cart centre 1.2 m LEFT of centre: left side at 1.8 m > 1.675 kerb edge -> 0.125 m onto the kerb, 0 into oncoming
        assert o["side"] == "left" and o["gap_m"] == 0.28 and o["far_side_m"] == 1.2, o
        assert o["onto_kerb_m"] == 0.12 and o["into_oncoming_m"] == 0.0, o
        print("hug_metrics self-check ok"); sys.exit(0)
    args = sys.argv[1:]
    as_pl = "--pl" in args          # emit Prolog pass/8 facts for rules/hug.pl instead of JSON
    for p in [a for a in args if a != "--pl"]:
        m = run_metrics(p)
        if not as_pl:
            print(json.dumps(m)); continue
        for o in m["obstacles"]:
            if not o.get("reached"): continue
            # module-qualified so `swipl rules/hug.pl facts.pl` puts them where the rules look
            print("hug:pass(run(%s, %s, %d), %g, %g, %g, %g, %g, %g, %g)." % (
                m["rig"].lower(), m["scenario"], m["seed"], o["obstacle_m"], o["obs_lat"],
                o["lat_pass"], o["gap_m"], o["clearance_m"], o["onto_kerb_m"], o["into_oncoming_m"]))
