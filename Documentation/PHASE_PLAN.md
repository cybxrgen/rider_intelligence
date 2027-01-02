# Phase Plan

**Stage 4A (lateral observability) delivered, awaiting review. Stage 4B (lateral task objectives) is not started or authorised.**

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are not recorded in this document.

## Current milestone: Gravito-Inertial Rider Controller (GIRC)
- Stage 0 (audit) and Stage 1 (state and load estimation) delivered. Stage 1 accepted (PR #13).
- Stage 2 (prediction and environment) delivered, awaiting user review. Stage 2.1 (lateral forecast) delivered; no lateral forecast passed.
- Stage 3 (shadow task planner) delivered, awaiting review. Stage 4 is not authorised.
- Stage 3 follow-up (balance characterization, real-bump readiness, live viewer) delivered, awaiting user review; one timing check fails at 5 m/s. Stage 3B-c stays gated.
- Stage 3 closeout delivered, awaiting review: hazard gate and COM diagnostics done; bump timing gate OPEN at 5 m/s. Stage 4 and 3B-c not authorised.
- Active rider integration delivered, awaiting review: opt-in `GIRC_LIVE` posture without steering (`PROJECT_STATE.md`). Steering-effort control is required before live can be ridden. An experimental steering-effort mode (off by default) is delivered, awaiting review and manual riding (`HANDOFF.md`). Longitudinal intent / anticipatory posture (off by default) is delivered on top of it, awaiting review. Longitudinal posture timing was then corrected (stacked delivery, awaiting manual check).
- Separate steering control from arm posture / IK. Evidence: `RIDER_CONVERGED_BASELINE_B2.md`.
- **Stage 3B-b.2 STOPPED / SUPERSEDED:** baseline characterization is suspended because the current pose system has a steering/arm feedback oscillation and is to be replaced.
- Re-characterize the unchanged-rider baseline only after the replacement exists, then re-state targets.
- **Carried into Stage 3B-c, mandatory before it:** stable event identity (1 of 18 runs split) and cached environment sampling (about 13 ms with 24 objects in the path). The 1.0 s
  timing envelope is accepted; errors from 1.0 to 1.5 s remain documented and `test_i` still fails.
- **Not authorized:** Stage 3B-c, Stage 4, M3 Stage 3B1 and later.

## Later phases (outline only; not planned in detail)
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
