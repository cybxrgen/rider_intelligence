# Handoff

## 1. Assignment
Gravito-Inertial Rider Controller (GIRC), staged with validation gates. This delivery: Stage 0 audit and Stage 1 only.

## 2. Status
Branch `girc-stage1-state-load` from `e2a545a` (`main` at delivery). One local commit, not pushed.
VERIFIED: state estimator, load estimator, 16 tests, probe. Suite 820 passed, 35 failed (same 35 as the unmodified base).
Nothing existing under `Simulation/` changed; nothing is connected to scenes or actuators. No visual inspection.

## 3. Findings for Stage 2/3
- Parked chassis sits about 5 deg nose-up: brace demand must be relative to the seated rest attitude, not to zero.
- Coordinated cornering appears as vertical load in the chassis frame, not lateral load.
- `previous_state` cannot be used for differences inside a force provider.

## 4. Open
Acceptance thresholds for Stage 2 are not set. Acceleration filter not chosen. Interface gaps: `ARCHITECTURE.md`, GIRC section.
The 8 to 9 Hz steering oscillation of the old pose system is untouched.

## 5. Next action
User review of Stage 1; then Stage 2 (extend `RiderTrajectoryPredictor`, define prediction error measures before judging them).
