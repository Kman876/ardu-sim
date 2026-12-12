"""Writes eval/REPORT.md: the table is computed from the raw result files; the prose limits come from LIMITS.md."""
import sys, os
HERE = os.path.dirname(os.path.realpath(__file__)); sys.path.insert(0, os.path.join(HERE, "checks"))
from common import *
rows = ["| rig | scenario | runs | reached (within 3 m of goal) | finished route, no crash | crashed | stuck (time limit) | min clearance m | avg km/h |", "|---|---|---|---|---|---|---|---|---|"]
for r in RIGS:
    for s in SCEN:
        m = summary(r, s)
        rows.append("| %s | %s | %d | %d | %d | %d | %d | %s | %s |" % (r, s, m["n"], m["reached"], m["finished"], m["crashed"], m["timeout"], m["clear"], m["kmh"]))
lim = os.path.join(HERE, "LIMITS.md")
open(os.path.join(HERE, "REPORT.md"), "w").write("# ArduPilot Rover in CARLA, rigs compared\n\n<!-- table:start -->\n" + "\n".join(rows) + "\n<!-- table:end -->\n\n" + (open(lim).read() if os.path.exists(lim) else ""))
print("wrote REPORT.md with", len(rows) - 2, "rows")
