#!/bin/bash
# Full Phase 2 evaluation: v2 weights on rig A + D, single + chicane, seeds 0-2
# Grades each episode with hug.pl
# Usage: bash eval/run_phase2_eval.sh [weights_path]

set -euo pipefail
VM=~/carla-vm/vmssh
WEIGHTS="${1:-learn/weights_v2.json}"
OUTDIR="traces/net_v2"
RESULTS=""

mkdir -p "$OUTDIR"

# Sync weights to guest
$VM "cat > ~/ardu-sim/learn/weights.json" < "$WEIGHTS"

for rig in A D; do
    for scenario in single chicane; do
        for seed in 0 1 2; do
            tag="${rig}_${scenario}_s${seed}"
            trace="$OUTDIR/${tag}.csv"
            echo "=== $tag $(date +%H:%M) ==="

            result=$($VM "cd ~/ardu-sim/sitl && flock -w 3000 ~/ardu-sim/carla.lock \
                ~/carla-env/bin/python run.py --rig $rig --scenario $scenario --seed $seed \
                --brake net --trace ~/ardu-sim/$trace" 2>&1 | tail -1)

            # Copy trace back
            $VM "cat ~/ardu-sim/$trace" > "$trace"

            # Parse result
            reached=$(echo "$result" | python3 -c "import sys,json; print(json.load(sys.stdin).get('reached',False))")
            clearance=$(echo "$result" | python3 -c "import sys,json; print(json.load(sys.stdin).get('min_clearance_m',-1))")
            speed=$(echo "$result" | python3 -c "import sys,json; print(json.load(sys.stdin).get('avg_speed_kmh',0))")
            reason=$(echo "$result" | python3 -c "import sys,json; print(json.load(sys.stdin).get('end_reason','?'))")

            echo "  reached=$reached clearance=$clearance speed=${speed}kmh reason=$reason"

            # Grade with hug.pl
            facts_file="/tmp/hug_${tag}.pl"
            ~/cart-asset/venv/bin/python eval/hug_metrics.py --pl "$trace" > "$facts_file"
            ~/cart-asset/venv/bin/python eval/brake_metrics.py --pl "$trace" >> "$facts_file"
            hug_result=$(swipl rules/hug.pl "$facts_file" \
                -g "findall(X, bad_pass(X,_,_), BP), findall(X, bad_brake(X,_), BB), \
                    length(BP, NBP), length(BB, NBB), \
                    format('bad_pass=~w bad_brake=~w~n', [NBP, NBB])" \
                -t halt 2>/dev/null || echo "hug_error")
            echo "  hug.pl: $hug_result"

            RESULTS="$RESULTS\n$tag | reached=$reached | clearance=$clearance | speed=$speed | $hug_result"
        done
    done
done

echo ""
echo "=== SUMMARY ==="
echo -e "$RESULTS"
