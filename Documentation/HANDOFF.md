# Handoff

## 1. Assignment
GIRC Stage 2: read-only motion prediction and environment integration, plus Stage 1 data-quality items. Stop after delivery.

## 2. Status
Branch `girc-stage2-prediction` from `69456e5` (Stage 1, PR #13; not yet in `main` at delivery). One local commit, not pushed.
Stage 1 items done: support coverage/validity, per-sample segment error (rms 0.0014, max 0.0059 m/s^2), orientation and velocity
in the read-only check, state lifetime documented. Results and limitations: `PROJECT_STATE.md`, GIRC Stage 2.

## 3. Note on method
Metrics were written in the eval tool before the first run; time constants were chosen on tuning manoeuvres. Held-out results were
looked at once and nothing was retuned afterwards. The disturbance test was changed after its first run (steering kick replaced by a command change).

## 4. Open
Lateral load forecast is worse than persistence. Yaw rate, acceleration and steering have no predictive model. No acceptance
thresholds for planner use. Player intent preview not used.

## 5. Next action
User review. Any fix to the lateral forecast must be chosen on tuning data and confirmed on NEW held-out manoeuvres.
