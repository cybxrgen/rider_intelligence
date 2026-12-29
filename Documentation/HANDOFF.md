# Handoff

## 1. Assignment
GIRC Stage 3 follow-up: balance characterization, real-bump standing readiness, interactive viewer. Shadow only.

## 2. Status
Branch `girc-stage3-followup` from `a7a9474` (PR #16). One local commit, not pushed. Results: `PROJECT_STATE.md`.
Suite 848 passed, 36 failed (35 baseline + the 5 m/s bump timing check, 41.0 ms against 40 ms; threshold kept).

## 3. For the user to judge
- Is `h*s` = 0.0975 m (1.6 cm in a gentle turn, 6 cm at 6 m/s^2) the hang-off you want?
- Should the lateral measurement be filtered before anything acts on it (straight-line jitter)?
- Should any detected event, not only a usable one, refuse the vertical-load forecast?
- Ride `Scenes/girc_debug.tscn` (procedure in `TESTING.md`).

## 4. Next action
User review. Stage 4 and Stage 3B-c need new authorization.
