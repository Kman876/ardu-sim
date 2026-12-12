"""P4: wall-clock ticks per second per rig while the kart drives (Kart at 20 Hz sync, throttle 0.5, 100 ticks = 5 s sim each,
rig.on_tick + sectors_cm every tick). Every rig must sustain >= 0.5 ticks/s. Control: the `none` rig gives the harness baseline,
and each sensor rig must still report all 72 sectors known at the end (sensors kept delivering while moving)."""
from common import probe, finish

TICKS = 100
BODY = r'''
k = setup()
try:
    for name in ("none", "A", "B", "C"):
        place(k); emit(dict(run(k, name, %d, throttle=0.5), case="drive"))
finally:
    sweep(k.world); k.close()
''' % TICKS
fails = []
for r in probe(BODY):
    n, tps, unk = r["rig"], r["ticks_per_s"], r["sectors"].count(65535)
    print("rig %-4s %6.2f ticks/s (%.1f x real time at 20 Hz), %d ticks, moved %.1f m, unknown sectors %d" % (n, tps, tps / 20, TICKS, r["moved_m"], unk))
    if tps < 0.5: fails.append("rig %s %.2f ticks/s < 0.5" % (n, tps))
    if n != "none" and unk: fails.append("rig %s %d unknown sectors after driving" % (n, unk))
    if r["moved_m"] < 1.0: fails.append("rig %s kart did not move (%.2f m)" % (n, r["moved_m"]))
finish(True, "RIG COST OK", fails)
