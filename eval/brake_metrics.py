"""Emit hug:tick/5 Prolog facts from trace CSVs for grading by rules/hug.pl.

Usage:
    python eval/brake_metrics.py --pl traces/policy/D_single_s0.csv  > /tmp/ticks.pl
    python eval/brake_metrics.py --check                              # self-check with hug.pl plunit tests

Each tick where the nearest obstacle is within decide_range_m emits:
    hug:tick(run(Rig, Scenario, Seed), T, Range_m, Closing_m_s, OwnSpeed_m_s).

hug.pl uses these to grade braking via braked_safely/1 and bad_brake/2.
"""
import csv, os, re, sys

CLEAR = 10001
V_UNKNOWN = -32768
DECIDE_RANGE_CM = 100 * 100  # 100 m in cm


def _run_term(fname):
    """Extract run(Rig, Scenario, Seed) from filename like D_single_s0.csv."""
    m = re.match(r"([A-Z]+)_(.+)_s(\d+)\.csv", os.path.basename(fname))
    if not m:
        return f"run(unknown, unknown, 0)"
    return f"run({m.group(1).lower()}, {m.group(2)}, {m.group(3)})"


def emit_ticks(fpath, out=sys.stdout):
    """Write hug:tick/5 facts for one trace CSV."""
    run = _run_term(fpath)
    n = 0
    with open(fpath) as f:
        for row in csv.DictReader(f):
            sectors = [int(x) for x in row["sectors"].split(";")]
            closing_raw = [int(x) for x in row["closing"].split(";")]
            own_speed = float(row["v"])
            t = float(row["t"])

            # nearest obstacle in cm
            nearest_cm = min((d for d in sectors if d < CLEAR), default=999999)
            if nearest_cm > DECIDE_RANGE_CM:
                continue

            nearest_m = nearest_cm / 100.0

            # closing speed for the nearest sector (cm/s -> m/s)
            nearest_idx = sectors.index(nearest_cm)
            c_raw = closing_raw[nearest_idx]
            closing_ms = 0.0 if c_raw == V_UNKNOWN else c_raw / 100.0

            out.write(f"hug:tick({run}, {t:.2f}, {nearest_m:.2f}, {closing_ms:.2f}, {own_speed:.3f}).\n")
            n += 1
    return n


def _self_check():
    """Verify that emitted facts are parseable by hug.pl and the existing plunit tests still pass."""
    import subprocess, tempfile

    # first check hug.pl tests still pass
    r = subprocess.run(["swipl", "-g", "run_tests", "-t", "halt", "rules/hug.pl"],
                       capture_output=True, text=True, cwd=os.path.join(os.path.dirname(__file__), ".."))
    if r.returncode != 0:
        print(f"FAIL: hug.pl tests failed:\n{r.stdout}\n{r.stderr}")
        sys.exit(1)
    print("  hug.pl plunit tests: PASS")

    # emit facts from a real trace and check Prolog can load them
    traces = []
    for d in ["traces/policy", "traces/uk", "traces/com", "traces/rat"]:
        full = os.path.join(os.path.dirname(__file__), "..", d)
        if os.path.isdir(full):
            for f in sorted(os.listdir(full)):
                if f.endswith(".csv"):
                    traces.append(os.path.join(full, f))
                    break
        if traces:
            break

    if not traces:
        print("  SKIP: no trace CSVs found")
        return

    with tempfile.NamedTemporaryFile(mode="w", suffix=".pl", delete=False) as tmp:
        n = emit_ticks(traces[0], out=tmp)
        tmp_path = tmp.name

    print(f"  emitted {n} tick facts from {os.path.basename(traces[0])}")

    # load facts into hug.pl and query for bad_brake count
    query = (f"consult('{tmp_path}'), "
             f"aggregate_all(count, bad_brake(_, _), N), "
             f"format('bad_brakes: ~w~n', [N])")
    r = subprocess.run(["swipl", "-g", query, "-t", "halt", "rules/hug.pl"],
                       capture_output=True, text=True,
                       cwd=os.path.join(os.path.dirname(__file__), ".."))
    os.unlink(tmp_path)

    if r.returncode != 0:
        print(f"FAIL: Prolog could not load emitted facts:\n{r.stdout}\n{r.stderr}")
        sys.exit(1)

    print(f"  Prolog loaded facts OK: {r.stdout.strip()}")
    print("  PASS")


if __name__ == "__main__":
    if "--check" in sys.argv:
        _self_check()
    elif "--pl" in sys.argv:
        files = sys.argv[sys.argv.index("--pl") + 1:]
        total = 0
        for f in files:
            total += emit_ticks(f)
        print(f"% {total} tick facts emitted from {len(files)} file(s)", file=sys.stderr)
    else:
        print("usage: brake_metrics.py --pl <trace.csv> [...]  |  --check")
