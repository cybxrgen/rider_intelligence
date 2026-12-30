# Handoff

## 1. Assignment
GIRC active rider integration: GIRC-driven pose generator with `LEGACY` / `GIRC_SHADOW` / `GIRC_LIVE`, legacy kept, no physics changes.

## 2. Status (at delivery)
Branch `girc-active-rider` from `main` `fded6f4` (PR #18 is merged there). One local commit, not pushed. No PR touched.

## 3. Active in `GIRC_LIVE`
Longitudinal posture, bracing (trunk, knees, elbows), tuck, crouch, lateral posture above 10 m/s, support release, steering-command torso cue, head level.
Diagnostic only: standing readiness, support role weights, predictions, desired COM velocity.
Not provided: steering, balance, low-speed counterbalance, gain modulation, lift-shift-sit.

## 4. Verification
- VERIFIED: every `Tests/test_*.gd` run file by file (Godot 4.7, headless): 861 passed, 36 failed; the `[FAIL]` names equal those of `fded6f4`.
  `test_tire_patch_sampler.gd` does not parse (pre-existing); `test_rider_trajectory.gd` prints a script error in `rider_encounter_view.gd` on base and branch.
  The viewer text changed after the full run; `test_girc_viewer.gd` and `test_girc_pose.gd` were re-run afterwards.
- VERIFIED: scripted isolated, legacy-vs-live and handover runs (results in `PROJECT_STATE.md`).
- VERIFIED: one software-rendered screenshot of the scene (text overlays only; posture and skeleton not judged visually).
- UNVERIFIED: manual ride (checklist in `TESTING.md`), rider behaviour over a real bump in live, hardware rendering.

## 5. Unresolved
No steering in live; lateral history dependence; no net rearward shift under braking; elbow saturation; cornering posture only seen during turn entry.

## 6. Next action
User review and decision: authorize a steering-effort task (arm torque towards a wanted bar effort, separate from posture) before further live riding.
