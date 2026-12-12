import glob, json, os
D = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "results")
RIGS = ["none", "A", "B", "C"]; SCEN = ["clear", "single", "chicane"]; SEEDS = [0, 1, 2]
FIELDS = {"rig": str, "scenario": str, "seed": int, "reached": bool, "collisions": int, "sim_seconds": (int, float),
          "wall_seconds": (int, float), "avg_speed_kmh": (int, float), "final_dist_to_goal_m": (int, float), "ticks_per_s": (int, float)}

def expected():
    """(rig, scenario, seed) cells: every rig x scenario at seed 0; seeds 1, 2 for the baseline and for the sensor rigs on the obstacle scenarios."""
    return [(r, s, sd) for r in RIGS for s in SCEN for sd in SEEDS if sd == 0 or r == "none" or s != "clear"]

def path(rig, sc, seed):
    return os.path.join(D, "%s_%s%s.json" % (rig, sc, "" if seed == 0 else "_s%d" % seed))

def load(rig, sc, seed=0):
    p = path(rig, sc, seed)
    return json.load(open(p)) if os.path.exists(p) else None

def runs(rig, sc):
    return [d for d in (load(rig, sc, sd) for sd in SEEDS) if d is not None]

def summary(rig, sc):
    """Aggregate over the episodes of one cell; used by report.py and recomputed by the report check."""
    rs = runs(rig, sc); n = len(rs)
    cl = [r["min_clearance_m"] for r in rs if r.get("min_clearance_m") is not None]
    return dict(n=n, reached=sum(r["reached"] for r in rs), crashed=sum(r["collisions"] > 0 for r in rs),
                finished=sum(r["collisions"] == 0 and r.get("end_reason") in ("goal", "mission complete") for r in rs),
                timeout=sum(r.get("end_reason") == "time limit" for r in rs), clear="-" if not cl else "%.2f" % min(cl),
                kmh="%.1f" % (sum(r["avg_speed_kmh"] for r in rs) / n))
