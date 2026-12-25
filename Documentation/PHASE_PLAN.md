# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are not recorded in this document.

## Current milestone (latest delivered work): rider intelligence Stage 2, environmental perception
- **Status:** delivered, awaiting review (`HANDOFF.md`). Infrastructure only; rider behaviour unchanged. A manual test scene with a debug view of the perception output is included (`ARCHITECTURE.md`).
- **Next, not authorized:** Stage 3 (trajectory prediction for the sampler, concurrent tasks, bump anticipation), then Stage 4 (scheduler validation against unscheduled control).
- **Also remaining, not authorized:** low-speed balance and airborne behaviour, the soft-braking and slow-turn grip-force increases, braking in a lean, gain tuning; anatomical joint frames; direction-dependent limits; hand default for an unconscious rider; elbow muscle follow-ups.
- **Not started and not authorized:** M3 Stage 3B1 and later.

## Later phases (outline only; not planned in detail)
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
