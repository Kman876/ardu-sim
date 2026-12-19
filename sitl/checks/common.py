"""Host side of the sitl checks: deploy sitl/ to the guest, run episodes there under the CARLA lock, parse the JSON line."""
import json, os, subprocess, sys
VMSSH = os.path.expanduser("~/carla-vm/vmssh")
SITL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def deploy():
    subprocess.run([os.path.join(SITL, "deploy.sh")], check=True)


def guest(cmd, timeout=1200, stdin=None):
    return subprocess.run([VMSSH, cmd], input=stdin, capture_output=True, text=True, timeout=timeout)


def episode(args, timeout=1200):
    """run.py <args> in the guest under the lock; returns (exit code, parsed final JSON or None, stdout lines, stderr)."""
    p = guest("cd ~/ardu-sim/sitl && flock -w 1200 ~/ardu-sim/carla.lock ~/carla-env/bin/python run.py " + args, timeout + 1300)
    lines = [l for l in p.stdout.splitlines() if l.strip()]
    try: res = json.loads(lines[-1]) if lines else None
    except ValueError: res = None
    if res is None: sys.stderr.write(p.stdout[-2000:] + p.stderr[-3000:])
    return p.returncode, res, lines, p.stderr


def finish(token, fails):
    for f in fails: print("FAIL:", f)
    if fails: sys.exit(1)
    print(token)
