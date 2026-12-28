# Handoff

## 1. Assignment
GIRC Stage 2.1: diagnose and, only if justified, correct the lateral apparent-gravity forecast. Read-only. Stop after delivery.

## 2. Status
Branch `girc-stage2.1-lateral` from `109f8e6` (Stage 2, PR #14). One local commit, not pushed.
Outcome: no correction passed; persistence retained; lateral load unavailable for planner use. Details: `PROJECT_STATE.md`.

## 3. For a later attempt
`held_out_lateral` has now been seen: any new candidate needs another held-out set. The unexplained part is how lateral load
changes in the future; it may depend on future steering and command changes that the present state does not contain
(hypothesis, not tested). A planner should use the measured lateral load, not a forecast.

## 4. Next action
User review. No Stage 3 without a new assignment.
