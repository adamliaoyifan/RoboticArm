# 2026-10-14 -- BASELINE G3: Claude online two-box integration after Cursor G2

- status: open
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- depends_on: none
- revision: 56b2a41ffc00d4e2292fe235863716519ea71d80
- generation: 3
- plan_revision: 3d11468
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-14 11:43 -- codex/gpt-5

User explicitly assigns the next task to Claude. Claim with agent_start.sh as eng/claude/glm-5.3 in a fresh CLI thread. The accepted G2 predecessor is closed; do not reopen it. Read the pinned plan from its exact commit (git show <plan_revision>:docs/plans/master_pack_g3_online_integration.md), create /tmp/elfin-master-pack-baseline-g3 on agent/eng/master-pack-baseline-g3 from 56b2a41, and leave Cursor and dirty master worktrees alone. This generation authorizes bounded headless Gazebo integration: complete original missing behavioral gates, allow only named wiring/map-handoff/capture repairs before freezing, then one scored two-box run. Preserve a complete failure boundary and stop on a genuine planning/execution failure; no algorithm/TF/Atlas/safety tuning. See plan for exact environment, commands, budgets, matrix and artifacts. File dispatch is runnable but does not mean a Claude process has started; use the lifecycle helpers for claim and result.

## Pointers

- `docs/plans/master_pack_g3_online_integration.md`
- `docs/agents/reviews/2026-10-14_1124_baseline-g2-review-closure.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`

## Open

- Continue accepted Cursor G2 from 56b2a41: complete B0-B3 and capture health, rehearse one box, freeze and run one two-inch20 online integration; graph/60s/2s unchanged; no master merge, n=3 or seed-chain.

## Claim -- eng/claude -- 2026-10-14 11:56 -- claude/glm-5.3

- started_at: 2026-10-14T11:56:14+08:00
- claimed_generation: 3
- claimed_plan_revision: 3d11468
- claimed_dependencies: none

## Result -- eng/claude -- 2026-10-14 12:56 -- claude/glm-5.3

- outcome: blocked
- completed_at: 2026-10-14T12:56:10+08:00
- revision: 20d548b
- tests: 1212 tests, failing IDs identical to 56b2a41 base (14 pre-existing), zero new failures; new test_leg_admission_none 3/3
- summary: B0/B1/B3, capture health, G3-0 and G3-2 green; G3-3 blocked at the post-release execution boundary: frozen mesh-collision suitcase on container trimesh drives ODE contact pathology and sustained RTF 0.032 (2.0 s sim retreat in 66 s wall), making every post-release wall budget (6 s handoff settle, 20 min scored sequence) unreachable. Missing decision: box collision primitive vs physics setting vs budget re-scope. Two driver defects fixed en route (no-admission typed execution crash, wall-vs-sim deadline artifact); no planner/TF/Atlas/ACM/budget change.
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/verdict.md
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/gate_matrix.json
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/summary.json

## Result -- eng/claude -- 2026-10-15 11:35 -- claude/glm-5.3

- outcome: blocked
- completed_at: 2026-10-15T11:35:21+08:00
- revision: e7fe0ed6
- tests: 1212 tests, failing IDs identical to 56b2a41 base; new tests green (leg admission 3, execute wait 5, primitive collision 4)
- summary: Wave 2 after the user's placed-box-primitive decision: RTF pathology gone (full certified route executed through release/retreat/return at healthy RTF; ExecuteTrajectory deadline made duration-aware). New first unmet gate: box geometry reference chain — perception-measured height 0.4174 is ~2x the physical resting thickness ~0.209 (XY correct, G1-identical => systematic), so all 828 slot z are one half-height high, the release drops 15.5 cm and the landing misses verify (err_xy 0.0573>0.04, fail-closed correct). Frozen perception/asset surface; missing decision: reconcile the geometry reference chain (truth source + height fix), then placed-primitive extents from the same source and rehearsal resumes. No scored run consumed.
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/verdict.md
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/gate_matrix.json


## Note -- eng/claude -- 2026-10-15 (wave 2, applied user decision)

User authorized placed-box primitive collision (2026-10-15). Applied at
e7fe0ed6 (visual mesh unchanged; carry/pick keep mesh collision). Result:
the ODE trimesh pathology is gone — rehearsal_09 executed the FULL
certified route (transit/traverse/insert/descend, release, retreat x3,
return) at healthy RTF. One more executor deadline defect fixed en route
(ExecuteTrajectory wall wait now floored at the leg's own duration;
rehearsal_07 died at RTF 0.98 on a 45 s deadline vs a ~45 s leg).

Still blocked, one layer deeper, first unmet gate G3-3 place verify:
perception-measured box height 0.4174 is ~2x the physical resting
thickness ~0.209 (XY correct; G1-identical, so systematic). Placement
consumes the measured height, so all 828 slots sit one half-height
(0.104 m) high; the release drop is 15.5 cm instead of 5 cm and the box
lands 5.7 cm off (err_xy 0.0573 > 0.04 — verify fails closed, correctly).
The GT record, the tier STLs (2-unit AABB at SDF scale 1.0) and the G1
GT-vs-detection z offset all disagree with each other in the same family.

Decision needed: reconcile the box geometry reference chain (pick the
truth source: mesh extents / catalog / measurement; fix the height
reference on the frozen perception/asset surface). The placed-body
primitive extents should then be set from the same reconciled source.
No scored run consumed; B2's live positive still pending behind this.

## Review request -- eng/claude -- 2026-10-15 (G3 fixes, integrate after review)

Per the user's integration order, the deterministic G3 repairs need a separate
review before they join the integration baseline. Scope = 20d548b + e7fe0ed6
on agent/eng/master-pack-baseline-g3 (driver/executor/instrumentation only;
no planner algorithm, TF, Atlas, ACM or frozen-budget change):

- 20d548b: copy-install identity fix; typed leg without certified admission
  no longer crashes (carrying checks fall back to the segment contract;
  regression test_leg_admission_none 3/3); driver trial tracebacks;
  --plan-timeout 180 runner arg; scripts/g3 evidence tooling (runner, suites,
  B1 twice-replay, B3 obstacle validation, inspect).
- e7fe0ed6: release-body box-primitive collision (user-authorized; visual
  mesh unchanged; 4 tests) and duration-aware ExecuteTrajectory wait
  (execute_wait_timeout_sec; 5 tests).

Regression: 1212 tests, failing IDs identical to the 56b2a41 base (14
pre-existing), zero new failures. Evidence:
docs/status/evidence/master_pack_recovery/2026-10-14_g3/ (verdict.md,
gate_matrix.json, summary.json). Review must conclude before the wave-3
freeze (single scored two-box run). Wave 3 (geometry chain) proceeds on the
same branch in parallel per the approved plan.
## Result -- eng/claude -- 2026-10-15 15:54 -- claude/glm-5.3

- outcome: blocked
- completed_at: 2026-10-15T15:54:20+08:00
- revision: 32fe3d20
- tests: 1430 tests at freeze: 21 pre-existing + 1 documented flake (isolated rerun passes), zero regressions; G2 frozen cold-reset x2 pass
- summary: Wave 3 closed the geometry chain: platform model 0.66->0.86 (root cause: boxes spawned 20cm above the visible platform), width/depth now the cargo-cloud AABB footprint (was lid plateau -8..10%), reusable sized-asset pipeline + manifest truth. rehearsal_11 full single-box cycle PASS (verify all four thresholds, commit, revision 1->2). Scored run: box 0 COMPLETE (pick/place/verify/commit/confirm + B5 handoff to the revision-2 map consumed by box 2); box 1 PLANNING_BUDGET_EXHAUSTED - the documented stochastic 60s search miss with a complete bundle. Missing decision: budget re-arm per box vs accept p^2 witness semantics vs single-box result.
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/verdict.md


## Note -- eng/claude -- 2026-10-15 (review 2026-10-15_1230 accepted; phase 0 measured)

All six review points verified against the code and accepted; two factual
errors in my plan are corrected on the record (no placed fields on
SelectPlacePathV2 — occupancy rides the frozen surface; the 20.4 s lazy
atlas load sat in request-wall time, not the 60 s budget — prewarm's
goal is cold-start latency, not budget recovery). Per the review's own
criterion I ran the phase-0 measurement before any ordering change
(wave4/phase0_ordering_measurement.md): under the wave-4 seeded order the
frozen box-2 request attempts ONE candidate and certifies (10.1 s vs
60 s, 6x margin, zero wasted attempts) — ordering is not the bottleneck.
Change 2 shelved with evidence; change 3 optional, to be validated
separately (cold latency) if pursued. No product code changed for 2/3.
## Result -- eng/claude -- 2026-10-15 17:51 -- claude/glm-5.3

- outcome: blocked
- completed_at: 2026-10-15T17:51:31+08:00
- revision: e1068132
- tests: 1434 tests, failing IDs identical to the freeze set; both scored runs' bundles complete
- summary: Authorized re-score at e1068132: box 0 completes the full cycle AGAIN (verify/commit/confirm); box 1 exhausts the 60 s budget with the atlas HEALTHY online (seeded=582, wave-4 single-rule identity) — the cause profile moved from identity to throughput: 5-8 s per candidate attempt under sim-stack CPU contention (isolated replay of the same request class certifies first-try in 10-16 s), 16 portal sampler misses within the budget. Ordering change measured and shelved per review 2026-10-15_1230 (phase-0: not the bottleneck). Open: per-box budget re-arm vs contention reduction vs sampler work vs single-box witness.
- evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/verdict.md

