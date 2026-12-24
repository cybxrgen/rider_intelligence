# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot. Replace this file on each assignment.

## 1. Assignment
Integrate a supplied 3D rider model as a visual-only replacement for the primitive rider.

## 2. Status
Done on local branch `rider-mesh-visual` (from `master` a85521e): `rider.glb`, `rider_mesh_visual.gd`, `U` toggle in `motorcycle_test.gd`. Physics untouched.

## 3. Verification
VERIFIED: suite 757 passed / 31 failed, same failures as before the change; identical physics state hash with and without the mesh; screenshots under Xvfb.
UNVERIFIED: real display or GPU, frame rate on target hardware, crash and released-grip poses.

## 4. Open
31 pre-existing test failures; `test_tire_patch_sampler.gd` does not parse. Four rider files had CRLF-only differences in the upload and were left alone. Model licence unverified.

## 5. Next action
User: run the scene, press `U`, judge proportions and hand placement.
