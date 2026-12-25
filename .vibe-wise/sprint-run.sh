#!/bin/bash
# Session-cron sprint runner: output streams to stdout. Commits are done afterwards by a Haiku helper in the session.
MODEL="claude-opus-5-5"; DIR="$HOME/ardu-sim"; TODAY="$(date +%F)"
REPORT="$DIR/.vibe-wise/reports/$TODAY.md"
export PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin"
[[ "$TODAY" > "2026-12-31" ]] && { echo "sprint window over"; exit 0; }
cd "$DIR" || exit 1
rm -f "$REPORT.stale"; [ -f "$REPORT" ] && mv "$REPORT" "$REPORT.stale"
timeout 3600 claude -p --strict-mcp-config --model "$MODEL" --effort low --permission-mode auto <<PROMPT
You are running unattended in ~/ardu-sim (hard cap 1 hour, then killed).
1. Run: graphify query "ardu-sim driving AI sprint plan". Read .vibe-wise/profile.md, project-map.md and the newest PLAN section of .vibe-wise/progress.md, and do that plan's driving-AI work.
2. Run every CARLA/sim run under: flock ~/ardu-sim/carla.lock <cmd>. Do not start the trading executor. Leave CONTRACT.md alone. Do not commit or push (a later helper does). No force-push or history rewrite.
3. Write the report to $REPORT. Order: title, one-line summary, then a "## Cart performance" section FIRST, containing: (a) one table per scenario and seed run this sprint with columns goal reached, collisions, min clearance (m), time to goal (s); (b) a comparison with the previous sprint's numbers (read the newest earlier file in ~/ardu-sim/.vibe-wise/reports/, say "no prior numbers" if none); (c) what changed in the cart's behaviour or model and why. Then a short "## Other" section for anything blocked. Housekeeping (commits, graphify) is NOT in the report body; at most one line at the very end.
PROMPT
echo "exit=$?"
[ -f "$REPORT" ] || echo "no report written"
