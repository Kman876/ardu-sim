"""P5: no self-hits / ghost returns in a real episode setting. Kart(spawn=2, cams=0) exactly as sitl/run.py (westbound lane -2,
cart centre 1.6 m ahead of the spawn point), no obstacles; per rig A/B/C: 8 braked ticks, then 100 ticks at throttle 1.0 (~20 m,
up to ~5 m/s). Every tick after the first camera frame, all 72 fused sectors must read >= 12 m and none unknown.
Diagnostic (ground truth, printed only, never fed to a rig): distance between the cart body mesh actor and the anchor, because a
mesh that does not follow the anchor is left behind as a ghost cart at the spawn point (seen at 170-180 deg, 132 cm, 2026-10-31).
Diagnostic also prints the mesh yaw error vs the anchor (parked at spawn 2 the attached mesh reports yaw 0 vs -168.9)."""
import sys
from common import probe, finish

BODY = r'''
k = Kart(cams=0, spawn=2, fps=20)
try:
    sweep(k.world); k.world.tick()
    start = (k.car.rx, k.car.ry, k.car.th)
    for name in ("A", "B", "C"):
        k.car.rx, k.car.ry, k.car.th = start; k.car.v = 0.0; k.car._place(); k.world.tick()
        rig = make_rig(name, k.world, k.car.anchor, k.dt)
        try:
            worst, first_full, body_off, body_yaw = None, None, 0.0, 0.0
            for i in range(108):
                k.step(1.0 if i >= 8 else 0.0, 0.0, 0.0 if i >= 8 else 1.0); rig.on_tick(k.world.get_snapshot().frame)
                s = rig.sectors_cm()
                if first_full is None and 65535 not in s: first_full = i
                if first_full is not None:
                    m = min(s); j = s.index(m); L = rig.layers()
                    if worst is None or m < worst[0]: worst = (m, j * 5, i, round(k.car.v, 2), {kk: v[j] for kk, v in L.items()}, s.count(65535))
                if k.car.mesh:
                    ta, tp = k.car.anchor.get_transform(), k.world.get_actor(k.car.parts[0]).get_transform()
                    body_off = max(body_off, math.hypot(ta.location.x - tp.location.x, ta.location.y - tp.location.y))
                    body_yaw = max(body_yaw, abs((ta.rotation.yaw - tp.rotation.yaw + 180) % 360 - 180))
            emit({"rig": name, "worst": worst, "first_full_tick": first_full, "max_body_mesh_offset_m": round(body_off, 2), "max_body_mesh_yaw_err_deg": round(body_yaw, 1),
                  "moved_m": round(math.hypot(k.car.rx - start[0], k.car.ry - start[1]), 1), "v_end": round(k.car.v, 2)})
        finally:
            rig.destroy(); k.world.tick()
finally:
    sweep(k.world); k.close()
'''
fails = []
for r in probe("import math\n" + BODY):
    w = r["worst"]
    print("rig %s nearest %.2f m at %d deg (tick %d, %.1f m/s) per kind %s, unknown %d; first full tick %s, moved %.1f m, end %.1f m/s, body mesh offset %.2f m"
          % (r["rig"], w[0] / 100, w[1], w[2], w[3], w[4], w[5], r["first_full_tick"], r["moved_m"], r["v_end"], r["max_body_mesh_offset_m"]))
    if r["first_full_tick"] is None or r["first_full_tick"] > 6: fails.append("rig %s sectors unknown until tick %s" % (r["rig"], r["first_full_tick"]))
    if w[0] < 1200: fails.append("rig %s return %d cm at %d deg with no obstacle" % (r["rig"], w[0], w[1]))
    if w[5]: fails.append("rig %s %d unknown sectors after the first full frame" % (r["rig"], w[5]))
    if r["moved_m"] < 10: fails.append("rig %s kart moved only %.1f m" % (r["rig"], r["moved_m"]))
    if r["max_body_mesh_offset_m"] > 0.3 or r["max_body_mesh_yaw_err_deg"] > 2:
        print("  note: cart body mesh off the anchor by %.2f m / %.1f deg (ground truth, diagnostic only)" % (r["max_body_mesh_offset_m"], r["max_body_mesh_yaw_err_deg"]))
finish(True, "RIG SELFHIT OK", fails)
