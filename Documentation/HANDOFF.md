# Handoff

## 1. Assignment
Stage 3 closeout: bump timing, COM target meaning and behaviour, jitter attribution, vertical-load hazard gate. Shadow only.

## 2. Status
Branch `girc-stage3-closeout` from `fe62891` (PR #17). One local commit, not pushed. PR #17 not modified.

## 3. Test report
`Tests/run_tests.gd`, run file by file (Godot 4.7 headless). Base `fe62891`: 848 passed, 36 failed. After: 851 passed, 36 failed,
identical failure list. The GIRC failure is `test_girc_bump.gd::test_a2` (now also checks the worst sampling phase).
Viewer: `Tools/girc_viewer_demo.gd` under Xvfb, scripted keys. Manual validation: NOT performed; checklist in `TESTING.md`.

## 4. What remains before Stage 3 can close
- Bump timing at 5 m/s: fix the early-prediction bias or accept a documented limit (user decision).
- The user's manual ride.
- Acceptance of: no low-speed counterbalance, target moves toward a fall, 8 Hz jitter until the old pose system is replaced.

## 5. Next action
User review. No Stage 3B-c or Stage 4 without new authorization.
