# Handoff

## 1. Assignment
GIRC Steering-Effort Controller: rider steers through physical arm actuation and grips only; independent DISABLED / SHADOW / LIVE mode.

## 2. Status (at delivery)
Branch `girc-steering-effort` from `main` `b2946fb` (PR #19 merged). One local commit, not pushed. No PR touched.
The core pathway and steering-only / combined riding work headless. Several assignment items are incomplete (section 6): not completion-ready.

## 3. What exists
`rider_steering_effort_controller.gd` (desired N m), `rider_arm_effort_mapper.gd` (N m -> arm-IK bar offset), composition and mode in
`rider_pose_source.gd`, `GircPoseGenerator.arm_solution()` (geometry query), F8 in `girc_debug.tscn`, `Tests/test_girc_steering.gd`,
tools in `Tests/girc_steering/` (`gate_a.gd`, `ride.gd`, `com_diag.gd`). Design and measurements: `ARCHITECTURE.md`, "GIRC steering effort".

## 4. Verification
- VERIFIED: every `Tests/test_*.gd` file by file (Godot 4.7, headless): 867 passed, 36 failed; the 36 names match `b2946fb`.
  `test_tire_patch_sampler.gd` does not load. After that run only the two speed-fade constants changed; `test_girc_steering.gd` was rerun (6/6).
- VERIFIED (scripted headless rides): upright, both grips held, no arm saturation for starts at 5-35 m/s (straight, left, right, reversal),
  full command and slalom at 8-35, braking 0.25 in a left turn at 15 and 25, GIRC posture active at 8-35.
- VERIFIED on an earlier build of this work only: releasing either hand at 10, 15 and 25 m/s stayed upright.
- UNVERIFIED: any manual or graphical riding.

## 5. Legacy mechanism (by reading `rider_steering_pose.gd`)
Arm targets offset from the true bar angle by a lean / bar feedback law, coupled with posture. Which part produces its oscillation was NOT analysed.

## 6. Open
- Turns started at 4 m/s fall as the bike coasts towards 2.5 m/s. No standstill or low-speed balance.
- Lean lags after release at high speed (about 0.09 rad still present 3-5 s after a right turn at 35 m/s).
- Mapper gain measured only for the built posture at centred bar; not for other torso / lateral postures or steering angles.
- No per-arm effort allocation: both arms are solved geometrically; saturation and released grip are only flagged.
- Gate A free-bar steering response not characterised separately. No throttle or commanded speed-change test.
- COM (held bike): target pose matches the lateral request, actual reaches about 40 % (0.022-0.024 of 0.06 m), in both orders, with no
  saturation; residual up to 0.009 m after returning. Cause (actuator compliance vs seat friction / contacts) NOT isolated.
  Rearward 0.06 reaches 0.049 held; braking / coast / acceleration comparison NOT run. Right grip released + rearward: left elbow saturates.
- The controller has the shape of a cascade (roll loop -> bar objective -> bar effort), similar in kind to the legacy law.

## 7. Manual check (`Scenes/girc_debug.tscn`)
Select pose GIRC_LIVE, press F8 until STEERING EFFORT: LIVE. Gain speed, then: ride straight 20 s; small left, release; small right; reversal;
slalom; brake in a turn. Watch for shake in the bar, slow return to upright, arm offset LIMITED, and wanted vs measured effort.

## 8. Next action
Manual riding by the user; then posture-dependent mapper characterisation and the braking COM comparison.
