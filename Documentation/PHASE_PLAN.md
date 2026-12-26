# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are not recorded in this document.

## Current milestone (latest delivered work): rider intelligence Stage 3B-a, encounter estimation
- **Status:** delivered, awaiting review (`HANDOFF.md`). Read only. One mandatory criterion is open: 40 ms timing to 1.5 s of lead (met to 1.0 s).
- **Not authorized:** Stage 3B-b (feasibility with oracle timing: bump task references driven by exact encounter times, option default off; sweep amplitude and phase lead at 5 and 8 m/s; if no setting
  meets `TESTING.md` within its hard limits, report which limit binds and stop) and Stage 3B-c (closed loop, gate, phases, fallbacks). Then Stage 4.
- **Not started and not authorized:** M3 Stage 3B1 and later.
- **Decision needed before 3B-c:** accept a shorter timing requirement (1.0 s of lead covers the 0.35 s the task needs), or authorize predictor work on new data.

## Later phases (outline only; not planned in detail)
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
