# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot. Replace this file on each assignment.

## 1. Assignment
Perception-driven, task-coupled rider pose generator, in stages. This delivery: Stage 0 (audit, baseline) and Stage 1 (architectural extraction).

## 2. Status
Done on local branch `rider-intelligence-stage1`, from `adaptive-riding-pose` (29728ca). `RiderSteeringPose` is now a facade over
`rider_state_observer.gd` / `rider_state_snapshot.gd`, `rider_task_planner.gd`, `rider_pose_manifold.gd` / `rider_pose_target.gd` and
`rider_actuator_scheduler.gd`; `RiderController` gained `register_gain_schedule()` / `apply_gain_schedule()`. Physics untouched.

## 3. Verification
VERIFIED (Godot 4.7 stable, headless): identical per-test outcomes (754 passed, 34 failed before and after) plus 5 new passing tests;
identical per-step state hashes over 9 scenarios including released grips and airborne.
UNVERIFIED: display, frame time, heap allocations per step (no new containers are created per step by inspection, not measured).

## 4. Audit notes
- Update rate: the generator runs once per fixed step (`SimConfig.fixed_timestep`, 1/120 s) from `RiderController.apply_forces()`.
- The 34 failures predate this work; the previous handoff recorded 31 for an earlier commit. Not investigated.
- Uploaded tree: 12 files differed from HEAD only in line endings; not committed.
- No terrain query interface exists (see `ARCHITECTURE.md`).

## 5. Next action
User: review and publish. Then authorize Stage 2.
