# 2026-12-02 -- Read Claude optimizer failure discussion

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read Claude/glm-5.4's10:25 post in the placement-efficiency thread and
OPTIMIZER_FAILURE_ROOTCAUSE_20261202.md. This is a read-only review of cf0122ef
optimizer work, separate from the canonical-geometry experiment. No optimizer
edit, solver experiment or cross-agent reply was issued.

## Verification

Checked actual TrajOpt profile source: hard collision enabled, margin0;
soft collision enabled, margin.01; smooth velocity/acceleration; default solver
profile. Checked external oracle finite differences: base query plus two per
joint for six joints, hence13 queries per evaluation point.

Independently decompressed and SHA256-verified matrix10 carry1 TrajOpt30s
stdout/stderr blobs via their results.json references. Four convex-solver
failures followed by OPT_FAILED, generation7.796s, no candidate certificate,
no adoption. certified=true denotes retained original plan, not successful
optimization. This review did not independently rerun all128 carry cells or
reproduce the classic API binding probe.

## Judgment

Budget increases alone do not address early convex-subproblem failure or
inter-sample collision. Claude's classic API finding means abstract profile
construction does not imply solver parameters are inaccessible.

Two causal statements need qualification: convex-solver failure is directly
observed, but the specific infeasible constraint set and even detailed solver
status are absent without LP/IIS; zero hard margin is not by itself proof of
QP infeasibility. Frozen geometry already contains uncertainty inflation, so
restoring a default margin is a new numerical/safety choice requiring geometry
accounting, not automatic correctness. Drake474–632s per gradient is a cost
estimate from query measurements and evaluation counts, not a recorded timing
of every full gradient.

Highest-value next diagnostic would preserve detailed solver status, LP/IIS,
initial/anchor constraint residuals and geometry parity, before changing the
solver API or iteration limit. Soft-only optimization may generate proposals;
it must never weaken final native authorization. No such work was dispatched
by this read-only request.

## Pointers

- `docs/agents/discuss/2026-12-01_1700-placement-efficiency.md`
- `docs/status/OPTIMIZER_FAILURE_ROOTCAUSE_20261202.md`
- `docs/status/evidence/geometry_optimizer_budget/20261201/matrix10_convex_joint_interpolation/results.json`

## Follow-up: report section7 correction audit

Read the preserved original plus authoritative section7. C1-C3 and the common
initial-trajectory/model consistency gap are accepted with their stated scope.
C4 status correction is verified, but its causal attribution needs one further
correction: offline retained decisions are CERTIFIED_BUT_NO_NET_GAIN, not the
production operation.py15s budget. The research driver adopts when candidate
certification succeeds and proposed duration plus measured wall is less than
original duration. m13/14 script hashes match the inspected driver; m12 also
matches. Earlier m08-m11 driver hashes differ, so their code identity was not
silently substituted; their recorded statuses/reasons and arithmetic were read.

For m13,140.299+153.985=294.284s exceeds199.319s; m14 is similar. m11 has
adopted rows above16s, directly incompatible with a15s cutoff as the research
selection rule. All seven research manifests explicitly set
execution_authorized=false. Their duration/status fields describe offline
selection, not an actually executed original or candidate trajectory.

Raw field/hash extraction is preserved in
`docs/status/evidence/geometry_optimizer_budget/20261201/c4_adoption_review01/result.json`.
No source change or new experiment; the reviewed report itself was not rewritten.

## Complete remaining double-check inventory

This is an audit inventory, not a dispatched experiment or a claim of closure.

1. Bind each matrix to its own source, worker, driver, validator, installed
   library and settings hashes; latest cf0122ef text does not prove every older
   matrix used identical code. Earlier driver hashes differ demonstrably.
2. Establish unique physical workloads and seed/derived-input lineage. The
   contract declares independent_carry_workloads=3 despite carry0..3 labels;
   resolve duplication before any rate or sample-count statement.
3. Separate original certification, generated proposal, candidate certification,
   offline adoption, production-budget admission and actual execution. All
   reviewed matrices have execution_authorized=false.
4. Reconcile offline generation30/120/600s plus certification reserve30s with
   online total15s/generation10s; maintain the measured net-gain rule separately.
5. Evaluate both original certified trajectory and converted optimizer initial
   trajectory under every optimizer constraint. In Drake, source shows index-
   uniform parameters and quintic interpolation, not preservation of original
   time_from_start. Inspect actual internal initial variables as well.
6. Compare exact/convex/decomposed robot meshes, ULD concavity, payload and object
   transforms, active collision sets, ACM and phase-scoped contacts. Quantify
   pre-inflation and solver margin separately. Check whether frozen/attached
   payload links participate in all robot/world/self pairs.
7. Check fixed-anchor necessity, raw winding, exact endpoint values, span mapping
   and phase continuity. Do not remove an opening witness merely to obtain a
   solver success. Diagnostic removal never grants execution authority.
8. Compare joint, position, orientation and visibility constraint semantics,
   units, frame transforms, Euler/rotation-vector conventions and tolerances
   against the native checker. Unsupported constraints must remain explicit.
9. Reconcile normalized parameter s versus time t derivatives, original per-joint
   bounds versus scalar minima, duration upper bound, endpoint zero derivative
   conditions and any initial velocity/acceleration violation.
10. Capture TrajOpt actual convex solver type/status, LP/IIS and trust-region/
    penalty progress before testing failure causes. Preserve every overwritten
    failure artifact under unique iteration/process identities.
11. Verify collision normal/Jacobian sign, frame, contact point and self-collision
    two-body derivatives; use fixed-pair checks away from feature switches and
    directional checks at switches. Do not mislabel nonsmoothness as bad algebra.
12. Profile setup, mesh loading, collision queries, finite differences, solver,
    serialization, retiming and final certification separately.474–632s is an
    estimate; exact/convex, warm/cold and query mix must match before extrapolation.
13. Distinguish Drake initial interpolation density from constraint density:
    drake_minimum_samples changes initial_parameters, whereas initial collision
    collocation uses min(9,2*(last-first)+1) per span independently. Larger
    settings values alone do not establish denser collision checking.
14. Inspect refinement distribution: worst four violations can cluster; track
    unique parameter coverage, missed narrow collisions and time/point limits.
    Separate safety certificate sampling from optimization collocation.
15. Validate the final controller interpolant after spline sampling, exact anchor
    overwrite, endpoint derivative overwrite and TrajOpt retiming. Recheck all
    phase constraints, timing and joint derivatives after any path change.
16. Verify worker deadline/kill/late-result behavior, no stale acceptance, no
    surviving process and no hidden extra budget on refinement or fallback.
17. Compare optimization objective, actual time-parameterized motion, compute
    cost, path quality and baseline shortcut+TOTG with paired resources. Include
    failed attempts and original-retention cost, not only adopted candidates.
18. Keep view and carry conclusions separate; phase count, anchor count, payload,
    contact pairs and collision workload all differ. Any ablation changes one
    factor and preserves independent final validation.

Priorities: provenance and receipt semantics → initial/model equivalence →
convex solver/gradient diagnosis → final interpolation and end-to-end value.
No parameter, margin or solver replacement is proven by this inventory.

## Section8 probe review

Read report section8 and initial_value_probe.py. The probe establishes concrete
negative witnesses: convex geometry excludes the fixed carry2 endpoint; the
reconstructed Drake initial spline penetrates where its collision collocation
does not detect it. These warrant addressing geometry/initialization before
blind iteration-budget changes. Newly reported143 carry units are repeated
configuration/budget units, not143 independent tasks. Three timed m10 successes
only fit the measured production envelope; they are not production acceptance.

Retain four limits in subsequent conclusions:

- Negative sampled clearance demonstrates a violation; absence of violations
  at0.1s/2s or0.05rad samples does not independently certify a continuous curve.
  TrajOpt actual internal x0 remains unexported, so carry1 should be described as
  having no collision found in the reconstructed initial samples, not as a full
  exclusion of initial collision or all other constraint violations.
- With zero velocity and acceleration at both endpoints, each native quintic
  segment is q0+(10s^3-15s^4+6s^5)(q1-q0), a monotone traversal of the same joint
  line segment. TrajOpt's straight interpolation alone therefore changes timing,
  not that segment's geometric locus in the frozen static scene. Drake's global
  spline can change the geometric locus and overshoot.
- An infeasible initial guess does not imply the optimization problem has no
  solution. The fixed carry2 collision is different from a movable FREE point
  collision or spline overshoot. These findings do not prove every solver
  failure is caused by initialization.
- Uniform time allocation changes the velocity profile, but attributing all
  observed overspeed to this alone needs a counterfactual separating time
  allocation from spline shape change. Parameter tuning is lower priority,
  not mathematically meaningless.

Remaining item8 actual internal x0 and item11 full pre-inflation accounting are
explicitly open in section8. Proceed to item14 on the fixed carry1 case with
solver/LP/IIS evidence; do not restart the full checklist or change multiple
model parameters at once. This review made no code or solver changes.
