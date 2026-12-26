# Handoff

## 1. Assignment
Rider intelligence Stage 3B-a: segment-based environmental encounter estimation. No rider behaviour. Stage 3B-b and 3B-c are not authorized.

## 2. Status
Local branch `rider-intelligence-stage3b-a`, from `main` `e8b19a9`. History: Stage 3A `4e93dc5` -> Stage 3B0 `6ff9e65` (same tree as the delivered `ca2843f`; merged by PR #8).
Added: `query_segment`, `RiderSegmentResult`, `RiderEncounter`, `RiderEnvironmentEncounterEstimator`, F8 overlay, tests, evaluation tool, agreed metrics. Predictor, physics, actuators unchanged.

## 3. Verification
VERIFIED: 799 passed, 35 failed (the 34 of the previous run plus the new mandatory timing test `test_i`); `test_tire_patch_sampler.gd` does not parse; `test_rider_steering_pose.gd` run separately (over 120 s here). Baseline re-run: previous columns bit-identical. Estimator leaves every body bit-identical.
NOT MET: 40 ms timing from 1.0 to 1.5 s of lead (`test_i`, worst 64 ms over the evaluation).
UNVERIFIED: the source of that error; boxes and curved approaches against measured tyre contact; interactive use of the diagnostic scene.

## 4. Open
Timing criterion; torso threshold is within phase spread at 8 m/s; query cost spikes with many solids in the path.

## 5. Next action
User: review, apply and publish; decide on the timing criterion before further stages.
