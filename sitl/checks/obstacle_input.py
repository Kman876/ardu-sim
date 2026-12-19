"""S3: an obstacle that exists ONLY in the MAVLink proximity input (OBSTACLE_DISTANCE from run.py --wall-at 4: a 60 m wide fake
wall square to the start heading, 4 m ahead of the cart centre, nothing in CARLA) makes Rover stop or divert: the cart
footprint never reaches the wall line (max_front_m < 4.0) and it does not reach the goal. Control: the same mission with no
wall reaches its goal (so the stop is caused by the proximity input, not by a broken mission)."""
from common import deploy, episode, finish

WALL = 4.0
deploy(); fails = []
rc, w, _, err = episode("--rig none --scenario clear --wall-at %g --time-limit 40" % WALL)  # stop happens within ~10 s
print("wall:", w)
if w is None: fails.append("wall episode produced no JSON (exit %d): %s" % (rc, err[-800:]))
else:
    if w["max_front_m"] >= WALL: fails.append("cart front reached %.2f m, crossed the wall line at %.1f m" % (w["max_front_m"], WALL))
    if w["reached"]: fails.append("reached the goal through the wall")
    if w["collisions"]: fails.append("collision in the wall run")
    if w["end_reason"].startswith("left AUTO"): fails.append("ArduPilot left AUTO: %s" % w["end_reason"])
rc, c, _, err = episode("--rig none --scenario clear")
print("control (no wall):", c)
if c is None: fails.append("control episode produced no JSON (exit %d)" % rc)
elif not c["reached"] or c["max_front_m"] <= WALL: fails.append("control run without the wall did not reach the goal")
finish("OBSTACLE INPUT OK", fails)
