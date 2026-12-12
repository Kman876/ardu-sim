"""Host side of the perception checks: deploy perception/ to the guest, run a probe there under the CARLA lock, parse RESULT lines."""
import json, os, subprocess, sys
VMSSH = os.path.expanduser("~/carla-vm/vmssh")
HERE = os.path.dirname(os.path.abspath(__file__)); SRC = os.path.dirname(HERE)
FWD = lambda s: [s[i % 72] for i in range(-4, 4)]          # sectors covering -20..+20 deg
REAR = lambda s: [s[i] for i in range(30, 42)]             # 150..210 deg
FRONT60 = lambda s: [s[i % 72] for i in range(-6, 6)]      # -30..+30 deg


def deploy():
    for rel in ("rigs.py", "checks/guest_common.py"):
        with open(os.path.join(SRC, rel), "rb") as f:
            subprocess.run([VMSSH, "mkdir -p ~/ardu-sim/perception/checks && cat > ~/ardu-sim/perception/" + rel], stdin=f, check=True)


def probe(body, timeout=600):
    """Run `body` (python using guest_common) in the guest under flock; return the list of RESULT objects."""
    deploy()
    code = "import sys, os; sys.path.insert(0, os.path.expanduser('~/ardu-sim/perception/checks'))\nfrom guest_common import *\n" + body
    p = subprocess.run([VMSSH, "flock ~/ardu-sim/carla.lock ~/carla-env/bin/python -u -"], input=code, text=True,
                       capture_output=True, timeout=timeout)
    res = [json.loads(l[7:]) for l in p.stdout.splitlines() if l.startswith("RESULT ")]
    if p.returncode != 0 or not res:
        sys.stderr.write(p.stdout[-3000:] + p.stderr[-3000:]); print("FAIL: guest probe exit %d" % p.returncode); sys.exit(2)
    return res


def finish(ok, token, fails):
    for f in fails: print("FAIL:", f)
    if ok and not fails: print(token); sys.exit(0)
    sys.exit(1)
