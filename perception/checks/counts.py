"""P1: sensor counts measured from live CARLA actors whose parent is the kart anchor (not from the rig's own bookkeeping).
Controls: before any rig and after destroy() nothing is attached; rig 'none' attaches nothing and reports all-clear."""
import sys
from common import probe, finish
import rigs  # CLEAR sentinel tracks rigs.MAX_M

BODY = r'''
def attached(k):
    out = []
    for a in k.world.get_actors().filter("sensor.*"):
        if a.parent is not None and a.parent.id == k.car.anchor.id:
            out.append({"type": a.type_id, "rel_yaw": round((a.get_transform().rotation.yaw - k.car.anchor.get_transform().rotation.yaw + 180) % 360 - 180, 1)})
    return out
k = setup()
try:
    emit({"phase": "before", "attached": attached(k)})
    for name in ("none", "A", "B", "C"):
        rig = make_rig(name, k.world, k.car.anchor, k.dt)
        try:
            for _ in range(3): k.step(0, 0, 1); rig.on_tick(k.world.get_snapshot().frame)
            emit({"phase": "live", "rig": name, "attached": attached(k), "counts": rig.counts, "sectors": rig.sectors_cm()})
        finally:
            rig.destroy(); k.world.tick()
        emit({"phase": "after", "rig": name, "attached": attached(k)})
finally:
    sweep(k.world); k.close()
'''
KIND = {"sensor.camera.depth": "camera", "sensor.other.radar": "radar", "sensor.lidar.ray_cast": "lidar", "sensor.other.obstacle": "ultrasonic"}
WANT = {"none": {}, "A": {"camera": 8}, "B": {"camera": 6, "radar": 1, "ultrasonic": 10}, "C": {"camera": 4, "lidar": 4, "radar": 2}}
fails = []
for r in probe(BODY):
    if r["phase"] != "live":
        print("%-6s %-4s attached sensors: %d" % (r["phase"], r.get("rig", ""), len(r["attached"])))
        if r["attached"]: fails.append("%s %s: %d sensors left on the anchor" % (r["phase"], r.get("rig"), len(r["attached"])))
        continue
    got = {}
    for a in r["attached"]: got[KIND.get(a["type"], a["type"])] = got.get(KIND.get(a["type"], a["type"]), 0) + 1
    radar_yaw = sorted(a["rel_yaw"] for a in r["attached"] if a["type"] == "sensor.other.radar")
    print("rig %-4s live on anchor %s radar yaw %s rig.counts %s" % (r["rig"], got, radar_yaw, {k: v for k, v in r["counts"].items() if v}))
    if got != WANT[r["rig"]]: fails.append("rig %s attached %s, want %s" % (r["rig"], got, WANT[r["rig"]]))
    if {k: v for k, v in r["counts"].items() if v} != got: fails.append("rig %s rig.counts %s disagree with live %s" % (r["rig"], r["counts"], got))
    if r["rig"] == "C" and not (len(radar_yaw) == 2 and abs(radar_yaw[0]) < 5 and abs(abs(radar_yaw[1]) - 180) < 5 or abs(abs(radar_yaw[0]) - 180) < 5 and abs(radar_yaw[1]) < 5):
        fails.append("rig C radars yaw %s, want one ~0 and one ~180" % radar_yaw)
    if r["rig"] == "none" and r["sectors"] != [rigs.CLEAR] * 72: fails.append("rig none sectors not all CLEAR")
finish(True, "RIG COUNTS OK", fails)
