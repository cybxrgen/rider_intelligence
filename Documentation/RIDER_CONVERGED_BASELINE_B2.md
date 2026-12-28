# Stage 3B-b.2: converged baseline characterization

> **STOPPED / SUPERSEDED - baseline not established.** Stopped by the user after a behavioral problem was found in `RiderSteeringPose`, which is scheduled for replacement. No baseline is approved.

**160 iterations (at 120 Hz or 240 Hz) is NOT approved as a converged baseline or as a runtime configuration.**

Base `1dc57e0` (PR #11 head), Godot 4.7.2 headless, Linux x86_64, one CPU core. No file under `Simulation/` changed; no physics or controller parameter changed in production.

## What was run
- Criteria pre-registered before any 240-iteration or five-phase 160 run: `Tests/converged_baseline_b2/criteria.json` (SHA-256 begins `f76f7a34671b3081`). B1's phase 3.00 results at 80 and 160 had already been seen.
- All 40 planned runs, and 5 of the 8 conditional 320-iteration runs. NOT RUN: 8 m/s 120 Hz/320 with bump, and 8 m/s 240 Hz/320 with and without bump.
- Data: `raw/` holds 61 compressed runs (45 new, 16 reused from B1's sweep after checksum match), `raw_sha256.txt`, `manifest.json`, `cost/`, `analysis/`.

## Findings up to the stop (pose system active in every run)
- **The registered criteria fail for 160 against 240:** 122 of 644 checks (actuator 111, constraint/support 9, acceleration 2; the acceleration checks all pass at 120 Hz).
- **Saturation:** brief actuator saturation (elbows, lumbar) in every 160 run, about 0.3 s after start and again at the bump. This also fails the zero-saturation criterion.
- Passed: five-phase torso and pelvis peak spread at 120 Hz/160 (under 15 %), and no-bump torso a50 RMS (about 0.255 m/s^2, limit 0.35).
- 120 against 240 Hz at 160: 18 of 96 checks fail; at 240: 5 of 32.
- The 120 Hz/160 nominal-phase runs reproduce B1 byte for byte. All 45 runs completed with no numerical or actuator fault, rejected step or release.
- The extension is incomplete: there is no 240 against 320 verdict.

Cost per physics step (mean of 5 and 8 m/s; one machine):

| Setting | median | p95 | real-time budget |
|---|---|---|---|
| 120 Hz / 10 | about 7.5 ms | about 9 ms | 8.33 ms |
| 120 Hz / 160 | about 62 ms | about 80 ms | 8.33 ms |
| 240 Hz / 160 | about 70 ms | 79-116 ms | 4.17 ms |

5, 20 and 320 iterations were not timed.

## Steering/arm feedback loop (why the stage stopped)

Reported by the user: the rider oscillates when upright on a straight road and not when leaned. Reproduced. The bar target is `steering_angle + clamp(drive_gain * (wanted - steering_angle) - hand_damping * rate)`, `drive_gain = 4`; the arms chase it and act on the bar through both grips.

Probe: `Tools/rider_ripple_probe.gd`; outputs and `run.sh` in `Tests/ripple_probe_results/`. Flat road, 2.5 to 4.6 s. "Shake" is the RMS of handlebar angular rate (rad/s) not explained by a 200 ms moving average; frequency is from zero crossings, not a spectrum.

| drive_gain (10 it) | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| shake, 5 m/s | 0.27 | 0.68 | 1.08 | 1.44 |
| shake, 8 m/s | 0.27 | 0.83 | 1.28 | 1.56 |

At gain 4 the frequency is about 8 to 9 Hz.

- **Iterations:** at gain 4, 40 iterations gives 0.21 at both speeds (the frequency reading there is noise).
- **Lean, 5 m/s:** 0, 1.3, 3.9, 7.5, 14.7 degrees give 1.44, 1.44, 1.45, 1.43, 0.17. At 8 m/s, 17.5 degrees gives 0.13.
- **Ablations, 5 m/s:** trunk and leg targets frozen, 1.22 (body pose not required). One hand released, 0.21; at 8 m/s only 0.82. Bar damping removed, no effect. Small elbow or lumbar target offsets, no effect.

**Bump peak torso ay50, m/s^2, nominal phase:**

| | 5 m/s | 8 m/s |
|---|---|---|
| gain 4, 10 it | 6.37 | 6.60 |
| gain 1, 10 it | 5.72 | 5.77 |
| gain 4, 40 it | 3.91 | 4.28 |
| gain 1, 40 it | 3.84 | 5.49 |

Gain 1 does not remove the iteration dependence of the bump response and is worse at 8 m/s with 40 iterations. **It is not a fix and was not applied.**

## Two different oscillations

The loop above is an **about 8 to 9 Hz handlebar** oscillation. Stage 3B-b.1 reported an **about 16 Hz vertical torso** component (spectrum, 1.5 to 5 s). Both weaken with more iterations, but **no evidence shows they are the same mode**, or that one is a harmonic of the other. That was not tested.

## Limitations
- One short deterministic run per case; no phase or parameter robustness.
- Why deep lean stops the shake is UNKNOWN (a steady one-sided hand load is an untested guess).
- Arms-frozen, all-frozen, hands-released and compliant-arms cases let the motorcycle fall and prove little; the hands-released "shake stops" observation is confounded by that.
- Gain changes apply from 1.5 s. Turning, disturbance recovery and stability at gain 1 were not assessed.
- A heavier-handlebar case did not apply its change and was discarded.
- B2 plots, B2-specific tests, and review of the timestep, bump-versus-flat and limit-margin tables were not done.

## Consequence
B1 and B2 measured the rider with this pose system active. Their data stand, but "the solver is under-converged" is not a complete explanation of the ripple, and no acceptance target should be derived from them.

## Next priority: replacement pose architecture
Separate **steering control** (decides bar torque or angle) from **arm posture / IK** (places the arms without acting as a hidden steering servo). Suggested acceptance checks, to be agreed: steering-loop stability tested apart from posture; upright and leaned; one and two hands; same qualitative behavior at 10 and 40 iterations.
