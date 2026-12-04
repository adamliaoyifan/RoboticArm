# 2026-11-19 -- Native regional coverage repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: COVERAGE
- base_revision: d8598908
- started_at: 2026-11-19T22:18:20+08:00
- completed_at: 2026-11-19T22:35:33+08:00

## Summary

Implemented admitted-region fairness and progressive existing-pose coverage after
g3 showed producer fairness did not reach native. Engineering passes; no new live
product result. Historical g3 FAIL1/3 and unlaunched mixed cases remain unchanged.

## Requirement

User-authorized repair, plan5acef11e, COVERAGE generation3. Preserve geometry,
support, time and count limits; measure current input only; no Atlas hard gate.

## Changed

SearchSchedule retains a region until admitted opportunity, exhaustion or a
bounded time share, and preserves deferred cursors across layer handoff.
Preparation charges slots on dispatch, interleaves progressive measured-grid
poses with the existing frontier, and gives contact quality the regional deadline.
placement_coverage owns deterministic spatial traversal; no new coordinates or
rounded safety identities. Updated architecture and existing regression skill.

## Verification

- New controls fail against old behavior; preserved baseline/tests.log.
- offline_final/run_tests.py:1221 collected=executed parents,153 subtests,0 bad.
- native_final/run.py:8/8 real ROS/native synthetic-fixture controls, no residuals.
- replay_g3.py:26/26 captured admission results identical; middle/shallow probes
  find admitted current-map poses, without claiming native reachability.
- Production build15 packages exit0/no drift; installed283/283 and syntax pass.
- Agent contract and skill checks pass; owned source diff check clean.

## Result

Pass at b416fe72efa1ea2828612bec0be42b35962a8dd6. New acceptance plan
ae845296335a64fe779eff84c92ea32c17d30089;7450 frozen hashes,2721 archived source
files and actual independent dirty patch. EVAL generation4 is dispatched through
the shared file mailbox to test/claude/glm-5.3: original3 once before mixed seeds.
Queue delivery is not execution. No engineering scored run or old-run rescore.

The pre-existing notify allocator again reused a just-completed Q-id (Q10);
use exact parent/subtask/generation/thread identities. No product behavior or
acceptance dependency relies on that id. Unrelated user/agent dirty work preserved.

## Pointers

- `docs/plans/PACKING_NATIVE_COVERAGE_REPAIR_20261119.md`
- `docs/plans/PACKING_NATIVE_COVERAGE_ACCEPTANCE_20261119.md`
- `docs/status/evidence/packing_native_coverage_repair/20261119/REPORT.md`
- `docs/agents/discuss/2026-11-19_2218_packing-native-coverage-repair.md`
- `docs/agents/discuss/2026-11-19_2235_packing-native-coverage-claude-g4.md`
