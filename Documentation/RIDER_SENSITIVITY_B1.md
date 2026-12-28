# Stage 3B-b.1: unchanged-rider timestep and solver sensitivity

Measurement and diagnosis only. No production file under `Simulation/` changed. Base `f02e71b`, Godot 4.7.2 headless, Linux x86_64. The Stage 3B-b experimental reference generator is absent from every run. Data, tables and plots: `Tests/sensitivity_b1/`. Commands: `TESTING.md`.

> **Later finding (Stage 3B-b.2):** every run here had `RiderSteeringPose` active, which has its own steering/arm feedback oscillation. The solver-convergence explanation below is incomplete;
> see `RIDER_CONVERGED_BASELINE_B2.md`.

## Summary

The reference setting (1/120 s, 10 iterations) is far from solver convergence. That accounts for most of the torso `ay50` sensitivity. The rider logic running at a different rate accounts for very little. Controller feedback plays a secondary part.

## Update path (verified in code)

Once per physics step, in `apply_forces` before velocity integration: `target_generator` (`RiderStateObserver.observe` -> `plan_motion` -> `RiderActuatorScheduler.schedule` -> `plan_support` -> `RiderPoseManifold.solve` -> `publish`), then `RiderPoseController.advance`, then `actuator.apply`. Then velocity integration, the constraint solve and position integration. So all reference generation runs at 240 Hz when physics does.

The PD actuators are implicit joint motors: rows solved in the same Gauss-Seidel loop as joints, grips and contacts. Delivered torque therefore depends on solver convergence even for identical targets. The `dt`-dependent gain caps in the explicit actuator path were never active (0 limited steps in all runs).

## Method

- Primary: 5 and 8 m/s x {1/120 s 10 it, 1/240 s 10 it, 1/120 s 40 it} x five phases, plus no-bump runs at two toe positions (all 20 pairs byte-identical).
- `hold_ref` (240 Hz): observer, planner, scheduler and manifold every second step, targets held, `advance` every step. With no supplied target velocity, `advance` derives it from the change per step, so it alternates; this mode is artifact-prone.
- `hold_all` (240 Hz): the same plus `advance` at 120 Hz; actuator targets, target velocities and gains sample-held over two steps.
- `replay`: all recorded actuator targets and gains, sample-held on the source time base.
- `replay_body`: only lumbar, hips, knees, ankles replayed; arms and neck stay closed loop.
- Sweep (phase 3.00): 5, 20, 80, 160 iterations at 1/120 s; 40 at 1/240 s.
- All modes are read over the reference run's physical-time window.
- Controls: 20 runs match committed digests; hold modes at 120 Hz and same-setting replays change nothing (one focused test, and 28 full-replay plus 12 body-replay pairs).

## Results

Torso `ay50` peak over the bump, m/s^2, median of five phases:

| Setting | 5 m/s | 8 m/s |
|---|---|---|
| 1/120, 10 it | 6.37 | 6.60 |
| 1/240, 10 it | 3.77 | 4.64 |
| 1/120, 40 it | 3.85 | 4.28 |
| 1/240, `hold_all` | 3.80 | 4.74 |
| 1/240, `hold_ref` | 3.85 | 4.67 |

Sweep, phase 3.00, 5 / 8 m/s:

| Setting | torso peak | joint anchor velocity residual RMS, m/s (5 m/s) | elbow_r torque RMS, Nm (5 m/s) |
|---|---|---|---|
| 120 Hz, 5 it | 6.49 / 6.06 | 0.355 | 11.5 |
| 120 Hz, 10 it | 6.37 / 6.60 | 0.254 | 10.8 |
| 120 Hz, 20 it | 4.36 / 4.70 | 0.052 (8 m/s: 0.059) | 8.2 |
| 120 Hz, 40 it | 3.92 / 4.28 | 0.154 | 14.2 |
| 120 Hz, 80 it | 3.50 / 3.65 | 0.077 | 19.6 |
| 120 Hz, 160 it | 3.46 / 3.53 | 0.012 | 23.8 |
| 240 Hz, 40 it | 3.64 / 3.76 | 0.075 | 19.5 |

The residual is not monotonic in the iteration count (20 iterations is below 40). It is a post-integration approximation and is not the solver's own convergence measure. Read it as indicative.

Body replay, torso `ay50` peak, median of five phases (no releases; roll differs by <= 0.02 rad RMS):

| World | Trunk/leg inputs from | 5 m/s | 8 m/s |
|---|---|---|---|
| 10 it | 10 it (closed loop) | 6.37 | 6.60 |
| 10 it | 40 it | 5.56 | 5.96 |
| 40 it | 10 it | 3.94 | 4.18 |
| 40 it | 40 it (closed loop) | 3.85 | 4.28 |

## The questions

1. **Reproduced?** Yes. Committed digests match bit for bit, and the five-phase medians show the same drop.
2. **Without a bump?** Yes. Torso peak 1.07 / 0.91 at the reference against about 0.2 at 240 Hz or 40 iterations. The reference run has a torso oscillation with a dominant 16 Hz component (RMS 0.51 / 0.48 against about 0.27); it is also present before the bump. With the same controller it is absent at 20 or more iterations, at 240 Hz and, at 5 m/s, at 5 iterations (where the RMS is still high, 0.45), so it depends on the solve, not on the bump. Which constraint chain produces it is unknown.
3. **Timestep?** At 10 iterations, 240 Hz lowers the peak by 2.60 / 1.96. Most of this looks like better convergence: 240 Hz/40 is within 0.25 of 120 Hz/80 and 120 Hz/160. A pure discretisation effect of that order is not excluded.
4. **Controller rate?** Little. Holding all reference generation at 120 Hz changes the 240 Hz bump peak by +0.03 / +0.10, against timestep differences of 2.60 / 1.96. Without a bump, `hold_ref` at 5 m/s shows 1.97 (8 m/s: 0.21); that single value is unexplained and may be the artifact described above.
5. **Iterations?** 40 against 10 lowers the peak by 2.52 / 2.32. The torso peak is nearly settled by 80 to 160 iterations (about 3.5). Actuator torques are not settled.
6. **Does the solver change the later references?** Yes. Against the reference run, 40 iterations gives RMS differences of about 0.29 / 0.33 m/s^2 in planner acceleration, 0.06 rad in the right elbow target and about 6 mm in the pelvis reference.
7. **Does holding references constant remove the difference?** Only partly testable. Full replay is invalid across settings: without steering feedback the roll departs before the bump (0.57 to 1.23 s) and grips release. Body replay, at 10 iterations with 40-iteration inputs, removes about 32 % / 27 % of the gap; the reverse swap changes about 4 % / -4 %. The difference mostly follows the solver setting. Feedback through trunk and leg references matters mainly in the under-converged world. The arms were never held.
8. **Sustained or oscillatory?** Mostly short-duration. Peak of the centred 100 ms average: 3.61 / 3.81 (reference), 2.20 / 2.96 (240 Hz), 2.33 / 3.20 (40 it). 200 ms: 1.71 / 2.34, 1.45 / 2.27, 1.49 / 2.47. At 8 m/s the 200 ms difference has no consistent sign; at 5 m/s about 15 % remains.
9. **Are the metrics comparable?** Duration is 50 ms at both timesteps. The historical window is not centred: `ay50(t)` equals the centred value at `t - dt` (8.3 ms early at 120 Hz, 4.2 ms at 240 Hz; tested). A time shift leaves a peak value unchanged apart from window edges, so it does not explain the differences. The historical metric is retained.
10. **Isolated and confounded.** Isolated: reproduction, presence without a bump, controller rate, the metric alignment, and iteration dependence with trunk/leg inputs fixed. Confounded: timestep discretisation against convergence; arm/steering feedback against the solve; anything full replay would have shown.

## Consequence for Stage 3B-b (inference, candidate not rerun)

The 15 % torso criterion was set from the 10-iteration baseline (<= 5.41 / <= 5.61). The unchanged rider at 40 iterations already measures 3.85 / 4.28. Improvements measured at the reference setting cannot be attributed to the reference motion without a converged comparison. This report does not say how the candidate behaves at higher iterations.

## Limits and gaps

- Sweep at one phase only; residual and spectrum measures are indicative.
- Rider contacts logged: seat and pegs. Contacts of other segments are not logged separately.
- Measured chassis acceleration is derivable from the logged velocity; the planned trunk reference is logged as the lumbar target.
- Solver warm-start values are the previous step's accumulated impulses; per-iteration convergence is not exposed and the solver was not modified.
- Only 42 raw runs are committed. The other 178 regenerate from `Tools/rider_sensitivity_run.sh`; `raw_sha256.txt` lists all 220. One batch was rerun and matched byte for byte; the whole set was not regenerated a second time, and no other machine was tried.
- The plots were spot-checked (one acceleration figure), not all reviewed.

## A further experiment that would separate the rest (not performed, not authorized here)

Repeat the primary matrix at 160 iterations for both timesteps and all phases. If the two agree across phases, the timestep effect is convergence; the converged values could then serve as the baseline for any later reference-only test.
