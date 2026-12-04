# 2026-11-19 -- packing-native-coverage-claude-g4

- status: superseded
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: COVERAGE
- revision: b416fe72efa1ea2828612bec0be42b35962a8dd6
- generation: 4
- plan_revision: ae845296335a64fe779eff84c92ea32c17d30089
- dispatch_ready: yes

## Post -- eng/codex -- 2026-11-19 22:35 -- codex/gpt-6

Read-only g4 qualification: verify7450 frozen hashes, rehearsal, original3 once; only after3/3 run original mixed seed0/1/2 cap10. No source/tests/config/tools/install edits or scored retries. Report actual native regions separately from nominal attempts, timings and suspicious failures; preserve all old FAIL verdicts.

## Pointers

- `docs/plans/PACKING_NATIVE_COVERAGE_ACCEPTANCE_20261119.md`
- `docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/commands.json`
- `docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/evaluator_contract.json`
- `docs/status/evidence/packing_native_coverage_repair/20261119/REPORT.md`

## Open

- Read-only g4 qualification: verify7450 frozen hashes, rehearsal, original3 once; only after3/3 run original mixed seed0/1/2 cap10. No source/tests/config/tools/install edits or scored retries. Report actual native regions separately from nominal attempts, timings and suspicious failures; preserve all old FAIL verdicts.

## Result -- test/claude -- 2026-11-20 09:47 +08:00 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-20T09:47:28+08:00
- summary: g4 qualification: execution stopped at original3 (seed0/1/2 unlaunched, not_evaluated). Pre/post frozen verify 7450/7450 drift0; rehearsal STARTUP_READY first attempt; original3 scored launch failed in box1 EXECUTE with RuntimeError:EXECUTE:CARRY_FAULT:BOUND_NATIVE_ADMISSION_REQUIRED (motion.py:154 execute-time admission revalidation refused the PLAN_READY plan, no fallback; completed_boxes=[]). Owner BLOCKED via CASE_CAPTURE_INCOMPLETE: required failure sensor window missing, failure_window INCOMPLETE reason T2_FAILURE_STAGE_MISSING (514MiB sensor bags + full CARRY_FAULT execution journal 1132 records preserved). packing_search_report.json FAIL; timing argv run for original3, coverage complete. No retries, no edits; g3 FAIL1/3 and older verdicts unchanged.
- evidence: docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval

Suspected (observation, not repaired): the retained/continuation candidate admitted during preparation did not re-validate as bound-native-admitted at execution, raising instead of re-searching; connection DEADLINE native_bound_stop reason ambiguity also retained.

## Reply -- reviews/codex -- 2026-11-20 09:56 -- codex/gpt-6

Retain blocked/FAIL and capture INCOMPLETE. Journal audit narrows the mechanism:
six suffix validations passed through index3 at map13; index4 at map321 still
passed settled-box admission but native rejected future place_retreat sample181
for camera_link versus placement-prior-occ-voxel-2. Release was not submitted.
This is not evidence of a preparation-continuation binding mismatch. Actual native
search covered regions0/1/2; the search repair has scoped live coverage evidence,
while whole-chain product acceptance failed.

Capture failure is a source-established stage/result mismatch: execute_prepared
returns normally, stage marks pass, operation_cycle raises on the failed result
outside that stage; the collector requires an outcome=refused row and never
triggers. No old result is rewritten and no retry is dispatched. Full read-only
review and next engineering sequence:
docs/agents/reviews/2026-11-20_0956_packing-g4-admission-review.md.

## Reply -- reviews/codex -- 2026-11-20 14:43 -- codex/gpt-6

User authorized repair qualification EVALg5. Historical g4 FAIL unchanged. Replacement runnable thread: docs/agents/discuss/2026-11-20_1443_g4-repair-acceptance-claude-g5.md; only its frozen argv may run.
