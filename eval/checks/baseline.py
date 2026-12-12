"""R3: the no-sensor baseline collides in every single/chicane episode and reaches the goal without collision in every clear episode."""
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from common import *
bad = []
for s in SCEN:
    rs = runs("none", s)
    if len(rs) != 3: bad.append("none %s has %d runs" % (s, len(rs))); continue
    print("none %-8s collided %d/3 reached %d/3" % (s, sum(r["collisions"] > 0 for r in rs), sum(r["reached"] for r in rs)))
    for r in rs:
        if s == "clear" and (r["collisions"] or not r["reached"]): bad.append("clear: baseline collided or did not arrive (seed %d)" % r["seed"])
        if s != "clear" and r["collisions"] < 1: bad.append("%s: baseline did not collide (seed %d)" % (s, r["seed"]))
if bad: print("FAIL:", "; ".join(bad)); sys.exit(1)
print("BASELINE CONTROL OK")
