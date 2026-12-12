"""P3: box behind the kart (near face 3.0 m from the cart centre, 1.8 m behind the rear bumper) is reported in the rear sectors
(150..210 deg) within 1 m by rig A (cameras), rig B ultrasonic layer (and fused), rig C LiDAR layer and rear radar (and fused),
while the forward sectors (-30..+30 deg) stay > 20 m. Negative control: same pose without the box -> rear sectors > 20 m."""
from common import probe, finish, REAR, FRONT60

BODY = r'''
k = setup()
try:
    for name in ("A", "B", "C"): emit(dict(run(k, name, 10), case="empty"))
    box, info = spawn_box(k, 3.0, behind=True)
    try:
        emit(dict(info, case="box"))
        for name in ("A", "B", "C"): emit(dict(run(k, name, 10), case="behind"))
    finally:
        box.destroy(); k.world.tick()
finally:
    sweep(k.world); k.close()
'''
NEED = {"A": ["camera"], "B": ["ultrasonic"], "C": ["lidar", "radar"]}
fails = []
for r in probe(BODY):
    if r["case"] == "box": print("box:", r); continue
    s, n = r["sectors"], r["rig"]; rm, fm = min(REAR(s)), min(FRONT60(s))
    per = {kk: min(REAR(v)) for kk, v in r["layers"].items()}
    print("%-6s rig %s rear min %.2f m, front min %.2f m; rear per kind %s" % (r["case"], n, rm / 100, fm / 100, per))
    if r["case"] == "empty":
        if rm < 2000: fails.append("empty rig %s rear %d cm" % (n, rm))
        continue
    if abs(rm - 300) > 100: fails.append("rig %s rear fused %d cm, want 300 +- 100" % (n, rm))
    if fm < 2000: fails.append("rig %s forward sectors %d cm with the box behind" % (n, fm))
    for kk in NEED[n]:
        if abs(per[kk] - 300) > 100: fails.append("rig %s %s rear %d cm, want 300 +- 100" % (n, kk, per[kk]))
    print("        error fused %+.2f m, %s" % (rm / 100 - 3.0, ", ".join("%s %+.2f m" % (kk, per[kk] / 100 - 3.0) for kk in per if per[kk] < 65535)))
finish(True, "RIG REAR OK", fails)
