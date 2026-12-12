"""R4: every table row in REPORT.md equals the row recomputed from the raw result files."""
import sys, os, re
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from common import *
rep = open(os.path.join(D, "..", "REPORT.md")).read()
m = re.search(r"<!-- table:start -->\n(.*?)\n<!-- table:end -->", rep, re.S)
if not m: print("FAIL: no table"); sys.exit(1)
got = {}
for line in m.group(1).splitlines()[2:]:
    c = [x.strip() for x in line.strip("|").split("|")]
    got[(c[0], c[1])] = c[2:]
bad = []
for r in RIGS:
    for s in SCEN:
        x = summary(r, s)
        want = [str(x["n"]), str(x["reached"]), str(x["finished"]), str(x["crashed"]), str(x["timeout"]), x["clear"], x["kmh"]]
        if got.get((r, s)) != want: bad.append("%s_%s report %s want %s" % (r, s, got.get((r, s)), want))
if len(got) != 12: bad.append("report has %d rows" % len(got))
if bad: print("FAIL:", "; ".join(bad)); sys.exit(1)
print("REPORT MATCHES RUNS")
