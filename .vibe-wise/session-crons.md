# Session crons (ardu-sim driving-AI sprint)

Date: 2026-12-20
Timezone: EST / Jamaica (cron times are as the tool stored them)

Session-only recurring crons die when Claude exits and auto-expire after 30 days. Re-arm by about 2027-01-15 by calling CronCreate again with the arguments below.

Live state (2026-12-20, from CronList):

- fbe082e3: `0 7 * * 5,6` (Fri and Sat 07:00), next run Dec 25 07:30. Replaces the old 9a868ad4.
- 25b70212: `0 22 * * 4` (Thu 22:00), next run Dec 24 22:30.
- 9a868ad4 (`0 7 * * 0,1,2,3,5,6`) was deleted on 2026-12-20 and is NOT live.
- 8e418d3e and c56c00c9 are older IDs from 2026-12-19 and are no longer live. Use only the IDs above.

Note: the 2026-12-31 stop could not be set. CronCreate only offers a 30-day auto-expiry.

The prompt used by both jobs is the block below. Recreate with CronCreate(cron=<expr>, recurring=true, prompt=<block>).

```text
ardu-sim driving-AI sprint (session cron). 1) Run via Bash (timeout 3700000 ms, foreground): bash ~/ardu-sim/.vibe-wise/sprint-run.sh . It runs the sprint on claude-opus-5-6 at low effort and writes ~/ardu-sim/.vibe-wise/reports/<date>.md. Do not substitute another model. 2) When it finishes, read the report. If it says BLOCKED, or the script failed, stop and tell the user; make no commits. 3) Otherwise launch ONE Agent with model haiku to close out, in ~/ardu-sim, identity Kman876 / 202227320+Kman876@users.noreply.github.com (never the gmail address). Message for BOTH commits: "Sprint YYYY-MM-DD HH:MM: <one-line summary from the report>". No force-push, no history rewrite. Steps: (a) on branch master, git add ONLY sprint changes (tracked-file edits, .vibe-wise/progress.md, new source files the sprint created; NOT venv, sitl/sitl, graphify-out, traces, reports), commit, git push origin master. (b) git checkout golfcart-mirror; git merge master (no-edit); git add -A; commit with the same message; git push golfcart golfcart-mirror:main. If main is rejected, push golfcart-mirror:ardu-sim instead and report it. (c) git checkout master; run graphify update . . Report both shas and any error.
```
