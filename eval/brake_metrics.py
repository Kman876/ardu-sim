"""Emit hug:tick/5 Prolog facts from trace CSVs for braked_safely grading.

Usage: python eval/brake_metrics.py traces/net_hi/A_single_s0.csv [...]
       Emits: hug:tick(run(Rig,Scenario,Seed), T, Range, Closing, OwnSpeed).
"""
import csv, os, re, sys

CLEAR = 65535  # no-obstacle sentinel in sectors

def emit_ticks(path):
    m = re.match(r"(\w+?)_(\w+)_s(\d+)\.csv$", os.path.basename(path))
    if not m:
        print(f"% skipped {path}: name doesn't match pattern", file=sys.stderr)
        return
    rig, sc, seed = m.group(1).lower(), m.group(2), int(m.group(3))
    run = f"run({rig}, {sc}, {seed})"

    with open(path) as f:
        for row in csv.DictReader(f):
            dists = [int(x) for x in row["sectors"].split(";")]
            closings = [int(x) for x in row["closing"].split(";")]
            v = float(row["v"])
            t = float(row["t"])

            # nearest obstacle range (in metres)
            nearest_i = min(range(len(dists)), key=lambda i: dists[i])
            d = dists[nearest_i]
            if d >= CLEAR:
                continue  # no obstacle visible
            range_m = d / 100.0
            # closing speed: positive = approaching (cm/s -> m/s)
            c = closings[nearest_i]
            closing_ms = c / 100.0 if c != -32768 else 0.0

            print(f"hug:tick({run}, {t:.2f}, {range_m:.2f}, {closing_ms:.2f}, {v:.3f}).")

if __name__ == "__main__":
    for p in sys.argv[1:]:
        emit_ticks(p)
