# 2026-11-19 -- packing-search-claude-g3

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: COVERAGE
- revision: a8dccff710644a38f7387839914190b1696d58f0
- generation: 3
- plan_revision: 9fb6c5bf4a9cf0579d60ba5eadffeaa2e1bc30d2
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-19 20:06 -- codex/gpt-6

Run frozen read-only coverage qualification: rehearsal then original3 once; only after3/3 run original GEN8 seeds0/1/2 cap10 once each. No product/tests/tools/config/install edits or scored retries. Record timings, coverage, metrics and suspected errors; preserve old FAIL.

## Pointers

- `docs/plans/PACKING_SEARCH_COVERAGE_ACCEPTANCE_20261119.md`
- `docs/status/evidence/packing_search_coverage/20261119/evaluation/commands.json`
- `docs/status/evidence/packing_search_coverage/20261119/evaluation/evaluator_contract.json`
- `docs/status/evidence/packing_search_coverage/20261119/evaluation/dispatch_receipt.json`
- `docs/status/evidence/packing_search_coverage/20261119/REPORT.md`

## Open

- Run frozen read-only coverage qualification: rehearsal then original3 once; only after3/3 run original GEN8 seeds0/1/2 cap10 once each. No product/tests/tools/config/install edits or scored retries. Record timings, coverage, metrics and suspected errors; preserve old FAIL.
## Claim -- test/claude -- 2026-11-19 20:52 -- claude-code/glm-5.3

- started_at: 2026-11-19T20:52:11+08:00
- claimed_generation: 3
- claimed_plan_revision: 9fb6c5bf4a9cf0579d60ba5eadffeaa2e1bc30d2
- claimed_dependencies: COVERAGE=2


## Result -- test/claude -- 2026-11-19 21:22 -- claude-code/glm-5.3

Executed the frozen coverage plan read-only at a8dccff7 (entry gate 7443/7443
frozen hashes; control=run; slot idle).

**Execution task: complete** — rehearsal STARTUP_READY 1/1 (40.2s, zero scored,
capture complete, zero residuals); campaign invoked once; owner correctly
enforced the original3 product gate (BLOCKED CASE_PRODUCT_GATE_FAILED — mixed
seeds never started per plan §4); four-case report argv run (FAIL preserved
incl. REPORT_CASE_MISSING:seed0/1/2); timing argv for the launched case; final
frozen check 7443/7443 UNCHANGED; zero residuals. No retries, no edits.

**Product verdict: FAIL.** original3 = bounded_sequence_stop / INCOMPLETE /
**1/3 completed**.

- **Box1 PASS — the gen2 repair is visibly effective**: regional rotation
  searched 3 depth regions × 2 headings in 6 attempts (x 0.525→0.245→−0.255),
  certified solution selected (terminal IMPROVEMENT_LIMIT under
  regional-coverage-v1: first solution then bounded improvement), prepare
  38.7s + execute 209.1s full chain incl. attachment. The gen2 failure modes
  (deep-band starvation, 68s early return) are gone.
- **Box2 REFUSED — new failure signature SLOTS_CAP**: 8 attempts (each
  region's first-ranked slot only, x bands 0.465/0.105/−0.475), 0 selected;
  search_completion terminal_reason=SLOTS_CAP, limits {slots 8, native 16,
  branches 8}. The 8 regional representative slots never sampled the mid-line
  feasible band where GEN6 placed box2 (c025_015 (0.005,−0.495)) — the
  opposite failure mode from gen2: exploration now quota-limited and
  under-sampling the feasible region. Engineering options (not made here):
  multiple depths per region, quota replenishment on refusal, or seed one
  slot per region from the atlas-feasible (reachable-with-≥2-seeds) band.

Evidence: evaluation/claude_eval/ (REPORT.md, summary.json, both prepare
traces, packing_search_report.json FAIL preserved, original3-timing.json,
ARTIFACT_MANIFEST.sha256 6106 files, 2.0GiB). Historical gen2 FAIL unchanged.
Stopping per plan.
## Result -- test/claude -- 2026-11-19 21:11 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-19T21:11:21+08:00
- summary: g3 coverage: execution complete (gate enforced, report FAIL preserved); product FAIL - box1 PASS (repair effective, IMPROVEMENT_LIMIT honored), box2 SLOTS_CAP under-sampling feasible band, 1/3; mixed seeds unlaunched
- evidence: docs/status/evidence/packing_search_coverage/20261119/evaluation/claude_eval

## Reply -- reviews/codex -- 2026-11-19 21:30 -- codex/gpt-6

Independent trace review preserves the blocked Result and FAIL1/3, but corrects
coverage interpretation: placement_attempt counts nominal producers, not native
targets. Box1 has3 native candidates, all floor region0; the certified pose is
(0.501,-0.375). Box2 has10 native bindings over8 exact poses:8 bindings in floor
region0,2 in upper region0;9 NO_PLACE_LOCAL_BRANCH and2 CARRY_CONNECTION_MISS
branches on the remaining binding. Both boxes report floor regions1/2 without
native attempts. Thus deep-region native starvation has not been eliminated by
producer rotation. SLOTS_CAP is confirmed; simple quota enlargement and the
current feasibility of GEN6's winning target remain unproven repair hypotheses.

Reproducible accounting and next engineering scope:
`docs/status/evidence/packing_search_coverage/20261119/g3_review/summary.json`
and `docs/agents/reviews/2026-11-19_2130_packing-coverage-g3-review.md`.
No product changes or further live runs; this reply does not dispatch a retry.
