# Handoff

## Current: engine audio Stage 1 (procedural combustion synthesis)
Branch `audio-stage1-combustion-synthesis` from `main` `5989c32` (clean tree at start). One local commit, not pushed.

**Assigned.** Procedural combustion sound for the R1 CP4, presentation only, no recordings.

**Done.** `Simulation/Presentation/Audio/`, integration in `Scenes/motorcycle_test.gd` (`X`, `-`, `=`; inherited by `girc_debug`), `Tests/test_engine_audio.gd`, a stale comment in `motorcycle_controls.gd`. No physics code changed. Design: `ARCHITECTURE.md`, "Engine audio".

**Verification.**
- VERIFIED: Godot 4.7 headless, file by file: 899 passed, 36 failed (same names as the base, 884 / 36); `test_tire_patch_sampler.gd` does not load on either.
- VERIFIED: both scenes with the dummy driver (throttle key, pause, reset, mute); no underrun after warm-up.
- VERIFIED: offline render of the drivetrain: no clipping, idle cycle measured at 1299 rpm.
- UNVERIFIED: anything audible. Nobody has listened; no real audio device, desktop or latency check.
- Read in full: `AGENTS.md`, `HANDOFF.md`, `PHASE_PLAN.md`. The large technical documents were read by section and search, not in full; the seven-file contradiction pass was therefore limited to engine / drivetrain statements.

**Open.** Pulse shape and loudness values are unjudged by ear. Pause holds the crank; queued audio (80-160 ms) plays out first. The earlier GIRC open items are unchanged (see Git history of this file and `PROJECT_STATE.md`).

**Next.** Manual listening with the list in `TESTING.md`; then the user decides on tuning or a later acoustic stage (not authorised).
