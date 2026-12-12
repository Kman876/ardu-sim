"""R2: every expected episode has a raw result file with every field right-typed and labels matching the file name."""
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from common import *
ok, bad = 0, []
cells = expected()
for r, s, sd in cells:
    d = load(r, s, sd)
    if d is None: bad.append("%s_%s seed %d missing" % (r, s, sd)); continue
    miss = [k for k, t in FIELDS.items() if k not in d or not isinstance(d[k], t)]
    for k in ("min_clearance_m", "end_reason"):
        if k not in d: miss.append(k)
    if (d.get("rig"), d.get("scenario"), d.get("seed")) != (r, s, sd): miss.append("labels")
    if d.get("sim_seconds", 0) <= 0 or d.get("wall_seconds", 0) <= 0: miss.append("zero time")
    if miss: bad.append("%s_%s seed %d: %s" % (r, s, sd, miss))
    else: ok += 1
extra = {os.path.basename(f) for f in glob.glob(os.path.join(D, "*.json"))} - {os.path.basename(path(*c)) for c in cells}
if extra: bad.append("unexpected files %s" % sorted(extra))
if bad: print("FAIL:", "; ".join(bad)); sys.exit(1)
print("EVAL COMPLETE runs=%d of %d" % (ok, len(cells)))
