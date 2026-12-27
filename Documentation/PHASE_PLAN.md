# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are not recorded in this document.

## Current milestone (latest delivered work): rider intelligence Stage 3B-b, reference-only feasibility
- **Status:** delivered, awaiting review (`HANDOFF.md`). Criteria met at the reference solver; not met for solver sensitivity (5 m/s torso) or on held-out phases at 8 m/s (peg load).
- **Recommended next experiment (needs authorization):** (1) measure why the unchanged rider's acceleration depends on step size and iterations, without changing the solver; (2) then re-state
  the baseline and targets at a setting where they converge; (3) search again, choosing on one phase set and judging on another, watching knee torque headroom.
- **Carried into Stage 3B-c, mandatory before it:** stable event identity (1 of 18 runs split) and cached environment sampling (about 13 ms with 24 objects in the path). The 1.0 s
  timing envelope is accepted; errors from 1.0 to 1.5 s remain documented and `test_i` still fails.
- **Not authorized:** Stage 3B-c, Stage 4, M3 Stage 3B1 and later.

## Later phases (outline only; not planned in detail)
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
