"""P2: box 6 m ahead (near face 6.0 m from the cart centre) is reported in the forward sectors (-20..+20 deg) at 6 m +- 1 m by
rigs A, B, C. Negative control: the same empty road gives nothing closer than 20 m in any of the 72 sectors and no unknown sectors.
Mirror control: the box moved 1.2 m to the right shows up in right-hand sectors (0..25 deg) and the left side (335..360) stays > 20 m,
for the fused output and for every sensor kind that covers it (catches a flipped y axis in camera/LiDAR/radar back-projection).
`none` is the no-sensor baseline (all CLEAR by contract) and is only checked for that."""
from common import probe, finish, FWD
import rigs  # CLEAR sentinel tracks rigs.MAX_M

BODY = r'''
k = setup()
try:
    for name in ("none", "A", "B", "C"): emit(dict(run(k, name, 10), case="empty"))
    for case, right in (("ahead", 0.0), ("right", 1.2)):
        box, info = spawn_box(k, 6.0, right=right)
        try:
            emit(dict(info, case="box_" + case))
            for name in ("A", "B", "C"): emit(dict(run(k, name, 10), case=case))
        finally:
            box.destroy(); k.world.tick()
finally:
    sweep(k.world); k.close()
'''
known = lambda s: [v for v in s if v != 65535]
fails = []
for r in probe(BODY):
    if r["case"].startswith("box"): print("box:", r); continue
    s, n, c = r["sectors"], r["rig"], r["case"]
    if c == "empty":
        m = min(known(s) or [65535]); unk = s.count(65535)
        print("empty  rig %-4s nearest return %.2f m (sector %d), unknown sectors %d, %.2f ticks/s" % (n, m / 100, s.index(m), unk, r["ticks_per_s"]))
        if n == "none":
            if s != [rigs.CLEAR] * 72: fails.append("none rig not all-clear")
        elif m < 2000 or unk: fails.append("empty road rig %s: nearest %d cm, %d unknown sectors" % (n, m, unk))
    elif c == "ahead":
        m = min(FWD(s)); per = {kk: min(FWD(v)) for kk, v in r["layers"].items()}
        print("ahead  rig %-4s forward min %.2f m, error %+.2f m; per kind %s" % (n, m / 100, m / 100 - 6.0, per))
        if abs(m - 600) > 100: fails.append("rig %s box ahead read %d cm, want 600 +- 100" % (n, m))
    else:
        rs, ls = min(s[0:5]), min(s[67:72]); print("right  rig %-4s right 0..25 deg min %.2f m (sector %d), left 335..360 min %.2f m" % (n, rs / 100, s.index(rs), ls / 100))
        if not (rs < 700 and ls >= 2000): fails.append("rig %s box right: right %d left %d" % (n, rs, ls))
        for kk, v in r["layers"].items():
            if kk == "ultrasonic": continue  # 4 m max, box is 6 m out
            krs, kls = min(v[0:5]), min(v[67:72]); print("        %-6s right %d cm, left %d cm" % (kk, krs, kls))
            if not (krs < 700 and kls >= 2000): fails.append("rig %s %s mirrored or missing: right %d left %d" % (n, kk, krs, kls))
finish(True, "RIG DETECT OK", fails)
