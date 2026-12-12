#!/bin/sh
# Mutation check for rules/hug.pl: break one rule at a time and confirm the tests notice.
# A mutant that still passes means the tests do not actually constrain that rule.
# Usage: sh rules/mutate.sh
set -u
SRC="$(dirname "$0")/hug.pl"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
fails=0; n=0

mutate() {   # name, sed expression
    n=$((n + 1))
    sed "$2" "$SRC" > "$TMP/m.pl"
    if cmp -s "$SRC" "$TMP/m.pl"; then
        echo "SKIPPED  $1  (mutation did not change the file)"; fails=$((fails + 1)); return
    fi
    if swipl -g run_tests -t halt "$TMP/m.pl" >/dev/null 2>&1; then
        echo "SURVIVED $1  <- tests do not catch this"; fails=$((fails + 1))
    else
        echo "killed   $1"
    fi
}

mutate "tight gap 0.5 -> 1.5"          's/^tight_gap(0.5)\./tight_gap(1.5)./'
mutate "gap band upper 1.2 -> 9.0"     's/^gap_band(0.5, 1.2)\./gap_band(0.5, 9.0)./'
mutate "gap band lower 0.5 -> 0.0"     's/^gap_band(0.5, 1.2)\./gap_band(0.0, 1.2)./'
mutate "safety floor 0.3 -> 0.0"       's/^safety_floor(0.3)\./safety_floor(0.0)./'
mutate "cart_half 0.60 -> 0.30"        's/^cart_half(0.60)\./cart_half(0.30)./'
mutate "obstacle_half 0.32 -> 0.10"    's/^obstacle_half(0.32)\./obstacle_half(0.10)./'
mutate "correct_side > becomes <"      's/correct_side(pass(_, _, ObsLat, LatPass, _, _, _, _)) :- LatPass > ObsLat\./correct_side(pass(_, _, ObsLat, LatPass, _, _, _, _)) :- LatPass < ObsLat./'
mutate "on_kerb never fires"           's/^on_kerb(pass(_, _, _, _, _, _, Kerb, _)) :- Kerb > 0\.0\./on_kerb(pass(_, _, _, _, _, _, Kerb, _)) :- Kerb > 99.0./'
mutate "off_road never fires"          's/Onc > O\./Onc > 99.0./'
mutate "depth tolerance 0.3 -> 99"     's/^depth_tolerance(0.3)\./depth_tolerance(99.0)./'
mutate "good_pass drops the side test" 's/^    correct_side(P),$/    true,/'
mutate "fits_road always true"         's/    M + CH =< E\./    M + CH =< E + 1000./'
mutate "holdback 4.5 -> 0"             's/^holdback_m(4.5)\./holdback_m(0.0)./'
mutate "design decel 1.5 -> 100"       's/^design_decel(1.5)\./design_decel(100.0)./'
mutate "reaction 0.3 -> 0"             's/^reaction_s(0.3)\./reaction_s(0.0)./'
mutate "stationary tol 0.25 -> 99"     's/^stationary_tol(0.25)\./stationary_tol(99.0)./'
mutate "decide range 100 -> 1"         's/^decide_range_m(100.0)\./decide_range_m(1.0)./'
mutate "slow range 60 -> 0"            's/^slow_range_m(60.0)\./slow_range_m(0.0)./'
mutate "envelope ignores the holdback" 's/    Free is D - H,/    Free is D,/'
mutate "in_my_lane always true"        's/    abs(Lat) =< W \/ 2\./    abs(Lat) =< W * 1000./'
mutate "normal gap 1.0 -> 0.1"         's/^hug_gap(1.0)\./hug_gap(0.1)./'
mutate "max gap 2.0 -> 99"             's/^max_gap(2.0)\./max_gap(99.0)./'
mutate "speed tiers all full speed"    's/speed_for_gap(G, V) :- G >= 0.5, !, V = 4.47\./speed_for_gap(G, V) :- G >= 0.5, !, V = 6.94./'
mutate "walking pace -> full speed"    's/speed_for_gap(_, 1.40)\./speed_for_gap(_, 6.94)./'
mutate "commit band 4.5 -> 99"         's/^commit_band_m(4.5, 9.0)\./commit_band_m(99.0, 199.0)./'
mutate "committed ignores the band"      's/^committed(R, C, Own) :- commit_band_m(_, Far), R =< Far, stationary(C, Own)\./committed(_, C, Own) :- stationary(C, Own)./'
mutate "committed ignores approach"      's/^committed(R, C, Own) :- commit_band_m(_, Far), R =< Far, stationary(C, Own)\./committed(R, _, _) :- commit_band_m(_, Far), R =< Far./'
mutate "committed never fires"           's/^committed(R, C, Own) :- commit_band_m(_, Far), R =< Far, stationary(C, Own)\./committed(R, C, Own) :- fail, R = C, C = Own./'
mutate "braked_safely always true"     's/braked_safely(tick(_, _, R, _, V)) :- safe_speed(R, S), V =< S + 0.05\./braked_safely(tick(_, _, _, _, _))./'

echo
if [ "$fails" -eq 0 ]; then
    echo "mutation check: all $n mutants killed"
else
    echo "mutation check: $fails of $n mutants SURVIVED"
fi
exit "$fails"
