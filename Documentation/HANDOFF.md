# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot. Replace this file on each assignment.

## 1. Assignment
Before Stage 3: a dedicated scene for manual testing of rider environment perception, with a debug visualizer.

## 2. Status
Done on local branch `rider-perception-debug-view`, from the Stage 2 commit 3d603bb. New: `Scenes/rider_perception_test.gd` / `.tscn`,
`Simulation/Debug/rider_perception_view.gd`, `perception_probe_path.gd`, `Tests/test_rider_perception_debug.gd`. No existing code changed.

## 3. Verification
VERIFIED: results in `PROJECT_STATE.md`; headless smoke run of the new scene; appearance from screenshots under Xvfb.
UNVERIFIED: hands-on use with a real keyboard, mouse and GPU.
Observation: the uploaded working tree differed from 3d603bb only in line endings; it was not modified.

## 4. Open
No trajectory predictor; the probe path is manual test input. The rider consumes no perception. Surface-change labels can overlap when
changes are close together. The 34 test failures predate this work and were not investigated.

## 5. Next action
User: try the scene, review and publish. Then authorize Stage 3.
