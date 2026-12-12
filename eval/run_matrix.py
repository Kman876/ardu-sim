"""Runs the 12 episodes (rigs none/A/B/C x scenarios clear/single/chicane), seed 0, one at a time in the guest under the CARLA lock,
and saves each final JSON line to eval/results/<rig>_<scenario>.json. Skips cells that already have a file unless --force."""
import json, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
VM = os.path.expanduser("~/carla-vm/vmssh")
force = "--force" in sys.argv
seed = int(sys.argv[sys.argv.index("--seed") + 1]) if "--seed" in sys.argv else 0
only = [a for a in sys.argv[1:] if not a.startswith("--") and not a.isdigit()]
subprocess.run([os.path.join(ROOT, "sitl", "deploy.sh")], check=True)
for rel in ("rigs.py",):
    with open(os.path.join(ROOT, "perception", rel), "rb") as f:
        subprocess.run([VM, "mkdir -p ~/ardu-sim/perception && cat > ~/ardu-sim/perception/" + rel], stdin=f, check=True)
os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
for rig in ("none", "A", "B", "C"):
    for sc in ("clear", "single", "chicane"):
        cell = "%s_%s" % (rig, sc)
        if only and cell not in only: continue
        out = os.path.join(HERE, "results", cell + (".json" if seed == 0 else "_s%d.json" % seed))
        if seed and rig != "none" and sc == "clear": continue  # repeats only where the outcome can differ
        if os.path.exists(out) and not force: print("skip", cell); continue
        t0 = time.time()
        p = subprocess.run([VM, "cd ~/ardu-sim/sitl && flock -w 3000 ~/ardu-sim/carla.lock ~/carla-env/bin/python run.py --rig %s --scenario %s --seed %d" % (rig, sc, seed)],
                           capture_output=True, text=True, timeout=3600)
        lines = [l for l in p.stdout.splitlines() if l.strip()]
        try: r = json.loads(lines[-1])
        except Exception: print("FAILED", cell, p.stderr[-1500:]); continue
        r["wall_total_s"] = round(time.time() - t0, 1)
        open(out, "w").write(json.dumps(r) + "\n")
        print(cell, json.dumps({k: r.get(k) for k in ("reached", "collisions", "min_clearance_m", "sim_seconds", "end_reason", "wall_seconds")}), flush=True)
