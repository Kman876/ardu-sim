#!/bin/bash
# Daily ardu-sim driving-AI sprint. Cron fires this; times are America/Jamaica (system TZ).
# DRY_RUN=1: check guard, dir, claude binary and model availability only; no sprint work.
MODEL="claude-opus-5-5"
LAST_DAY="2026-12-31"
DIR="$HOME/ardu-sim"
TODAY="$(date +%F)"
STAMP="$(date +%F\ %H:%M)"
REPORT="$DIR/.vibe-wise/reports/$TODAY.md"
LOG="$DIR/.vibe-wise/reports/cron.log"
mkdir -p "$DIR/.vibe-wise/reports"
export PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin"
log(){ echo "$(date -Is) $*" >> "$LOG"; }

[[ "$TODAY" > "$LAST_DAY" ]] && { log "past $LAST_DAY, exiting"; exit 0; }
cd "$DIR" || { log "no $DIR"; exit 1; }
command -v claude >/dev/null || { log "claude not found"; exit 1; }

# Availability probe: never substitute another model.
PROBE="$(timeout 180 claude -p "Reply with exactly: OK" --model "$MODEL" --effort low 2>&1 | tail -c 400)"
if [[ "$PROBE" != *OK* ]]; then
  log "model $MODEL unavailable: $PROBE"
  printf '# Sprint report %s\n\nStopped: model `%s` is not available, nothing was run and no other model was substituted.\n\nProbe output: %s\n' "$TODAY" "$MODEL" "$PROBE" > "$REPORT"
  exit 0
fi
if [[ "$DRY_RUN" == 1 ]]; then log "dry run ok: guard passed, dir ok, $MODEL answered"; echo "dry run ok"; exit 0; fi

log "sprint start"
timeout 3600 claude -p --strict-mcp-config --model "$MODEL" --effort low --permission-mode auto >> "$LOG" 2>&1 <<PROMPT
You are running unattended from cron in ~/ardu-sim (hard cap 1 hour, then you are killed).
1. Run: graphify query "ardu-sim driving AI sprint plan". Read .vibe-wise/profile.md, project-map.md and the newest PLAN section of .vibe-wise/progress.md, and do that plan's driving-AI work.
2. Do not start the trading executor. Leave CONTRACT.md alone. Do not force-push or rewrite history.
3. At the end, spawn a Haiku subagent (Agent tool, model haiku) to do two commits and the graphify save (graphify update .). Both commits use the same message naming this sprint: "Sprint $STAMP: <one-line summary taken from the report>" (write the report first so you can read the summary from it). (a) Commit and push to origin as usual. (b) Then commit the entirety of ~/ardu-sim (skip nothing the .gitignore does not skip) as its own second commit and push it to the golfcart remote, branch main: if the golfcart remote is missing run git remote add golfcart https://github.com/VaugnWHR/Automated-Golf-Cart-UTECH-JA-2026 first. Never force-push. If main is rejected, push to a branch named ardu-sim instead and leave theirs untouched. Record any auth or permission error in the report. Commit identity: Kman876 noreply 202227320+Kman876@users.noreply.github.com, never the gmail address.
4. (Do this BEFORE step 3.) Write a short report to $REPORT: what was done, results, commit hash, anything blocked.
PROMPT
rc=$?
log "sprint end rc=$rc"
[[ -f "$REPORT" ]] || printf '# Sprint report %s\n\nNo report written by the run (exit code %s). See cron.log.\n' "$TODAY" "$rc" > "$REPORT"
