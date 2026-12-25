"""S4: the episode API. `run.py --rig none --scenario clear --out f` prints exactly one JSON line on stdout with the contract keys
and types, and writes the same line to f. Negative controls: `--scenario single` with the blind `none` rig must report the
collision honestly (collisions >= 1, reached false, min_clearance_m < 0.05 m = contact), and an unknown rig name must exit non-zero."""
import json
from common import deploy, episode, guest, finish

KEYS = {"rig": str, "scenario": str, "seed": int, "reached": bool, "collisions": int, "sim_seconds": float,
        "wall_seconds": float, "avg_speed_kmh": float, "final_dist_to_goal_m": float, "ticks_per_s": float}
deploy(); fails = []
rc, r, lines, err = episode("--rig none --scenario clear --seed 3 --out /tmp/sitl_api.json")
print("clear:", r)
if r is None or rc != 0: fails.append("no JSON / exit %d" % rc)
else:
    if len(lines) != 1: fails.append("stdout has %d lines, expected 1" % len(lines))
    for k, t in KEYS.items():
        if k not in r: fails.append("missing key %s" % k)
        elif not (isinstance(r[k], t) or (t is float and isinstance(r[k], int) and not isinstance(r[k], bool))): fails.append("%s has type %s" % (k, type(r[k]).__name__))
    if "min_clearance_m" not in r or r["min_clearance_m"] is not None: fails.append("min_clearance_m should be present and null with no obstacles")
    if (r.get("rig"), r.get("scenario"), r.get("seed")) != ("none", "clear", 3): fails.append("echoed rig/scenario/seed wrong")
    if not r.get("sim_seconds", 0) > 0 or not r.get("wall_seconds", 0) > 0: fails.append("non-positive times")
    f = guest("cat /tmp/sitl_api.json", 60).stdout.strip()
    if not f or json.loads(f) != r: fails.append("--out file differs from stdout")
rc, s, _, err = episode("--rig none --scenario single")
print("single, blind rig:", s)
if s is None: fails.append("single episode produced no JSON (exit %d)" % rc)
elif not (s["collisions"] >= 1 and not s["reached"] and s["min_clearance_m"] is not None and s["min_clearance_m"] < 0.05):  # CartBody refuses the overlapping step, so contact = last pose within one 5 ms step
    fails.append("blind rig vs obstacle not reported as a collision: %s" % s)
bad = guest("cd ~/ardu-sim/sitl && ~/carla-env/bin/python run.py --rig Z --scenario clear", 120)
print("unknown rig exit code:", bad.returncode)
if bad.returncode == 0: fails.append("unknown rig accepted")
finish("EPISODE API OK", fails)
