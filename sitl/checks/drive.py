"""S2: ArduRover in AUTO flies the 4-waypoint mission on the open road (scenario `clear`, rig `none`) and the kart ends within
3 m of the last waypoint, 0 collisions, peak speed <= 24.1 km/h. Control: same world/bridge with ArduPilot not running
(run.py --no-autopilot 20) must leave the kart within 1 m of its start, so the motion comes from the firmware."""
from common import deploy, episode, finish

deploy(); fails = []
rc, r, _, err = episode("--rig none --scenario clear")
print("drive:", r)
if r is None: fails.append("drive episode produced no JSON (exit %d): %s" % (rc, err[-800:]))
else:
    if r["final_dist_to_goal_m"] > 3.0: fails.append("ended %.2f m from the last waypoint (> 3 m)" % r["final_dist_to_goal_m"])
    if r["collisions"] != 0: fails.append("%d collisions" % r["collisions"])
    if r["peak_speed_kmh"] > 24.1: fails.append("peak speed %.2f km/h > 24.1" % r["peak_speed_kmh"])
    if r["dist_from_start_m"] < 90: fails.append("kart only moved %.1f m" % r["dist_from_start_m"])
    if r["end_reason"] not in ("goal", "mission complete"): fails.append("ended by %s" % r["end_reason"])
rc, c, _, err = episode("--rig none --scenario clear --no-autopilot 20")
print("control (no ArduPilot):", c)
if c is None: fails.append("control run produced no JSON (exit %d)" % rc)
elif c["dist_from_start_m"] > 1.0: fails.append("control run moved %.2f m without ArduPilot (> 1 m)" % c["dist_from_start_m"])
finish("SITL DRIVE OK", fails)
