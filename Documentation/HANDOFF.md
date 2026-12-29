# Handoff

## 1. Assignment
GIRC Stage 3: shadow predictive rider task planner. Stop at the Stage 3 gate.

## 2. Status
Branch `girc-stage3-planner` from `e6fb998` (Stage 2.1, PR #15). One local commit, not pushed.
Planner, task set, prediction policy, separate vertical-load forecast, observer, tests and replay done. Results and the one
failed threshold: `PROJECT_STATE.md`.

## 3. Open for review
- Balance gain (`LEAN_SHARE` 0.15, `COM_HEIGHT` 0.65) and all brace thresholds are design values needing your judgement.
- Brace uses inertial acceleration only; genuine pitch-dive gravity is excluded for lack of a seated rest reference.
- Approved forecasts are recorded but unused by any objective.

## 4. Next action
User review. Stage 4 (allocator, impedance) needs a new assignment.
