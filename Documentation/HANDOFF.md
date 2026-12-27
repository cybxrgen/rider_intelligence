# Handoff

## 1. Assignment
Rider intelligence Stage 3B-b: can reference motion alone absorb the bump? Oracle timing; no closed loop.

## 2. Status
Local branch `rider-intelligence-stage3b-b`, from `main` `d20efc3` (merge of PR #9). Added an experimental generator (not installed by default), the feasibility tool, a test, hooks in the baseline
tool, and `Tests/bump_feasibility/`. Physics, actuators, gains, limits, grips, solver defaults, predictor and estimator unchanged.

## 3. Verification
VERIFIED: 801 passed, 35 failed (the same 35 as at Stage 3B-a, including `test_i`); `test_tire_patch_sampler.gd` does not parse. Validation data regenerated from the committed code; zero-offset and no-bump runs bit-identical.
NOT MET: same-direction improvement for the 5 m/s torso peak at dt 1/240 and 40 iterations; hard limits on held-out phases at 8 m/s (peg load, up to 9 N).
UNVERIFIED: the cause of the solver dependence; anything visual; robustness to timing error (timing was exact).

## 4. Open
Verdict: feasible at the reference solver, not robust. One parameter set per speed. `candidates` must not be treated as tuned controller values.

## 5. Next action
User: review, apply and publish; decide on the recommended solver-dependence measurement before any Stage 3B-c.
