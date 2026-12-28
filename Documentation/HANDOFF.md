# Handoff

## 1. Assignment
Rider intelligence Stage 3B-b.2, converged baseline characterization. **STOPPED / SUPERSEDED by the user: baseline not established.**

## 2. Status
Local branch `rider-intelligence-stage3b-b2` from `1dc57e0`. Preserved: data, criteria, timing and analysis (`Tests/converged_baseline_b2/`), the steering-loop probe and results
(`Tools/rider_ripple_probe.gd`, `Tests/ripple_probe_results/`), tools, and `RIDER_CONVERGED_BASELINE_B2.md`. Nothing under `Simulation/` changed. Not pushed; no pull request.

Verification at closeout: 804 passed, 35 failed (unchanged); `test_tire_patch_sampler.gd` does not parse.

## 3. Why suspended
`RiderSteeringPose` drives a handlebar/arm feedback loop that oscillates (about 8 to 9 Hz) upright at 10 iterations. It grows with `drive_gain`. The pose system is to be replaced,
so a baseline measured with it is not worth establishing. 160 iterations is not approved as baseline or runtime setting.

## 4. Open
See the report's limitations. Three 320-iteration runs are deliberately not run. The 8 to 9 Hz steering oscillation and B1's 16 Hz torso ripple are not shown to be related.

## 5. Next action
Design the replacement pose architecture with steering control separated from arm posture/IK. Stage 3B-c stays unauthorized. Do not change `drive_gain` in production.
