# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are not recorded in this document.

## Current milestone (latest delivered work): rider intelligence Stage 3B0, bump anticipation design and baseline
- **Status:** delivered, awaiting review (`HANDOFF.md`). Measurement and design only; rider behaviour and physics unchanged.
- **Not authorized:** Stage 3B (below); then Stage 4 (scheduler validation against unscheduled control).
- **Not started and not authorized:** M3 Stage 3B1 and later.

## Next checkpoint: proposed assignment, rider intelligence Stage 3B (needs explicit authorization)
Base: the accepted Stage 3B0 commit. Design: `ARCHITECTURE.md`, "Bump task design". Criteria: `TESTING.md`. Three commits, each a review stop.

1. **3B-a, encounter estimate (read-only).** Add the provider segment query with half-width (base answers UNSUPPORTED; adapter exact for ramps and boxes) and an estimator giving front and rear entry
   and exit, height, length, status, source id and age. Accept: height within 5 mm and edges within 0.02 m on the test ramps at any speed; a 0.05 m wide object within the tyre half-width is found;
   unknown never reads as clear; arrival error <= 40 ms up to 1.5 s lead; world digest unchanged.
2. **3B-b, feasibility with oracle timing.** Bump task references driven by exact encounter times from the test (not perception), option default off. Sweep amplitude and phase lead on 5 and 8 m/s.
   If no setting meets the thresholds within the hard limits, report which limit binds and stop. Do not change gains, muscles, solver or physics to pass.
3. **3B-c, closed loop.** Connect the estimator, implement the gate, phases and fallbacks, run the full criteria and the fallback cases (stale, UNKNOWN, withdrawn path, second bump). Option stays off
   by default until accepted.

Before 3B-b: review whether the solver-setting dependence recorded in `PROJECT_STATE.md` needs its own investigation.

## Later phases (outline only; not planned in detail)
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
