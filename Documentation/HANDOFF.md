# Handoff

## Current: GIRC Stage 4A (observation only)
Branch `girc-stage4a-lateral-observability` from `main` `aa0bbcd`. One local commit, not pushed.
Findings: `PROJECT_STATE.md`, "GIRC Stage 4A". Suite 884 passed, 36 failed (identical to base). All runs scripted/headless;
one software-rendered screenshot of the panel. The user has since reproduced it; see "Stage 4A follow-up" in `PROJECT_STATE.md`. Two open defects: F5 lean limits and R reset (same section).
Next: user review and manual recording; then decide Stage 4B. Text below is the earlier handoff and is historical.

## 1. Assignment
Diagnose and correct longitudinal posture timing latency (intent -> anticipation -> task -> trajectory -> joints -> body).

## 2. Status (at delivery)
Branch `girc-posture-timing` from `19fa2d3` (head of PR #21, observed open and unmerged; PR #20 also open). One local commit, not pushed.
STACKED ON PR #21. Their open points still stand.

## 3. Corrected
- Forecast model: demand = requested authority, scheduled `lead` 0.35 s ahead of the control ramps, 40 % taken at onset.
  Before, it followed the lever 0.3 s ahead through the 1 m/s^2 dead zone, so long ramps started late and crept.
- Composition: longitudinal modes gate their own terms; drive preparation needs a drivetrain that can transmit, not forward speed.
- Pose target: faster bounded trajectory for Z / BRACE / LEG in longitudinal modes only (`OFF` unchanged).
Figures: `ARCHITECTURE.md`, "Longitudinal timing".

## 4. Correction of the previous handoff
"Actual about 10 mm of 41 mm" mixed the posture's effect with the displacement braking itself causes. Against an otherwise identical
neutral-posture run the posture moved the real COM 31-34 mm (old code, short ramps).

## 5. Verification
- VERIFIED: every `Tests/test_*.gd` file by file (Godot 4.7, headless): 878 passed, 36 failed, the same names as at `19fa2d3`;
  `test_tire_patch_sampler.gd` does not load.
- VERIFIED: both scenes run headless without script errors; the new viewer lines executed headless.
- UNVERIFIED: viewer and F5 layout on a display; manual riding; whether the timing now FEELS right.

## 6. Remaining physical limits (cause not isolated; no gain, limit or physics changes)
- Default torques, full braking: real COM effect about 33 of 41 mm (80 %); pelvis 35 of 48 mm. Largest tracking errors: elbows,
  shoulders (closed chain with the grips); hips and knees grow when the posture is commanded (seat / peg contact suspected).
- Apply times 0-0.15 s leave no window: body half way at 0.19-0.21 s, deceleration at 0.05-0.13 s.
- Long ramps: the body moves early, then stalls well short (about 18 of 30 mm at 1.5 s apply) until the demand is much larger.

## 7. Open
- Task objective ripples a few mm with measured deceleration (reactive term); the trajectory absorbs it.
- Alternating brake / throttle faster than 1 Hz: the two forecasts cross-fade for about 0.1 s.
- Launch: preparation starts at clutch bite, so a dumped clutch leaves almost no window. Nothing at a standstill with clutch pulled.
- `lead`, `prep_share` and the trajectory values are judged from headless traces only.

## 8. Manual check (`Scenes/girc_debug.tscn`)
Pose GIRC_LIVE, F8 to steering LIVE, F11 to PREDICTIVE; F10 freezes. Record (F6) and note, for apply times 0.15, 0.8, 1.5 s (F5):
does bracing start on the key press; is it ahead of the forward lurch; any rebound or overshoot; release; tap braking; part
braking; launch (hold clutch, throttle, release). The STAGES line shows task -> trajectory -> target pose -> body.

## 9. Next action
Manual riding; then isolate what stalls the body on long ramps (seat friction against arm closed chain).
