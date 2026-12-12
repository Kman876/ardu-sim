"""The policy's constants, with rules/hug.pl as the single source of truth.

The numbers live in the Prolog rules, because the rules are what grade the runs. If the policy carried its
own copy they would drift, and the policy would be judged against thresholds it was never built to meet.

The guest has no SWI-Prolog, so the values are generated on the host into constants.json, which records the
SHA-256 of the hug.pl they came from. Loading checks that hash against the hug.pl present, so a stale JSON
is an error rather than a silently wrong policy. There is no default to fall back on, by design.

    host:  ~/cart-asset/venv/bin/python learn/constants.py --generate
    read:  from constants import C
"""
import hashlib, json, os, shutil, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
HUG_PL = os.path.join(HERE, "..", "rules", "hug.pl")
CACHE = os.path.join(HERE, "constants.json")


def _sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def from_prolog(path=HUG_PL):
    goal = "constants(L), forall(member(K-V, L), format('~w ~w~n', [K, V]))"
    out = subprocess.run(["swipl", "-q", "-g", goal, "-t", "halt", path],
                         capture_output=True, text=True, check=True).stdout
    c = {}
    for line in out.strip().splitlines():
        k, v = line.split()
        c[k] = float(v)
    if not c:
        raise RuntimeError("no constants from %s" % path)
    return c


def generate(path=HUG_PL, cache=CACHE):
    c = from_prolog(path)
    with open(cache, "w") as f:
        json.dump({"hug_pl_sha256": _sha(path), "constants": c}, f, indent=2, sort_keys=True)
    return c


def load(path=HUG_PL, cache=CACHE):
    if shutil.which("swipl") and os.path.exists(path):
        return from_prolog(path)                       # host: always straight from the rules
    if not os.path.exists(cache):
        raise RuntimeError("no swipl and no %s: run `python learn/constants.py --generate` on the host "
                           "and deploy it" % cache)
    with open(cache) as f:
        blob = json.load(f)
    if not os.path.exists(path):
        # Without the rules we cannot prove the cache is current, and an unverifiable constant is the
        # drift this module exists to stop. Deploy rules/hug.pl alongside the policy.
        raise RuntimeError("%s not found: cannot verify %s is current" % (path, cache))
    if blob.get("hug_pl_sha256") != _sha(path):
        raise RuntimeError("%s is stale: it was generated from a different rules/hug.pl. Regenerate it on "
                           "the host and redeploy." % cache)
    return {k: float(v) for k, v in blob["constants"].items()}


C = load()

if __name__ == "__main__":
    if "--generate" in sys.argv:
        print(json.dumps(generate(), indent=2, sort_keys=True))
    else:
        print(json.dumps(C, indent=2, sort_keys=True))
