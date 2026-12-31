# Handoff

## 1. Assignment
Longitudinal intent and predictive rider posture: intent / delivery / measurement separation, anticipatory + reactive bracing,
brake-setting awareness, F5 steering / brake panel. No lateral lean, no ABS / TC.

## 2. Status (at delivery)
Branch `girc-longitudinal-intent` from `04cb665` (head of PR #20, observed open and unmerged). One local commit, not pushed.
STACKED ON PR #20: apply after it. PR #20's own open points (steering) still stand.

## 3. Implemented
`rider_control_intent.gd`, `rider_longitudinal_anticipator.gd`, composition and `OFF / REACTIVE / PREDICTIVE` in `rider_pose_source.gd`
(default OFF; F11 in `girc_debug.tscn`; acts only with pose GIRC_LIVE), `set_throttle_request` (no physics effect), F5 subsections.
Control paths, mappings and measurements: `ARCHITECTURE.md`, "Longitudinal intent and anticipation".

## 4. Verification
- VERIFIED: every `Tests/test_*.gd` file by file (Godot 4.7, headless): 875 passed, 36 failed, the same names as at `04cb665`;
  `test_tire_patch_sampler.gd` does not load. `test_girc_longitudinal.gd` was corrected (float compare) and rerun within that total.
- VERIFIED: `motorcycle_test.tscn` and `girc_debug.tscn` run headless without script errors.
- UNVERIFIED: the F5 layout and F11 telemetry were not looked at on a display; no manual riding.

## 5. Open
- Physical tracking limits the effect: planned rearward COM about 41 mm under default full braking, actual about 10 mm.
  Cause not isolated; gains, limits and physics untouched.
- Lead over reactive posture is modest (LEAD 0.3 s; earliest visible in COM with long application times).
- High front torque (450 N m) saturates arm joints (30 step-joint samples reactive, 22 predictive).
- Brake forecast limits are measured on the flat default ground and prototype only. Drive forecast is 7-12 % high (no drag).
- Throttle launch from rest is not anticipated (posture is gated below 2 m/s, by the existing generator).
- Full-to-partial braking and repeated application were not run as scenarios; chatter was not measured.
- Release uses the brake ramp (unchanged). Release delay / separate release time not justified by this work.

## 6. Manual check (`Scenes/girc_debug.tscn`)
Pose GIRC_LIVE, F8 to steering LIVE, F11 to REACTIVE, gain speed, brake (S), front (V), rear (B), tap and hold, release, throttle.
Repeat in PREDICTIVE. In F5 set long application times and repeat. Watch: preparation on key press, forward lurch, relaxation on
release, no brace when stationary, none with torque 0.

## 7. Next action
Review and manual comparison; then find why actual COM follows so little of the planned longitudinal shift.
