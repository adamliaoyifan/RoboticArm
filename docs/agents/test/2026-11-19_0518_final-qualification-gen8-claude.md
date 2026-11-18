# 2026-11-19 05:18 — final-qualification-gen8 — test/claude/glm-5.3

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FINAL-QUALIFICATION-CLAUDE
- revision: 485db91c
- generation: 8
- plan_revision: 485db91c

## Summary

Parent POST-REFACTOR-ACCEPTANCE-20261118; generation 8; plan
`docs/plans/FINAL_QUALIFICATION_G8_20261119.md`@485db91c; base 4e177cbc
(FAILURE-WINDOW-REPAIR=1, collector runtime 8c73189b). Single read-only owner
run of three additional fresh mixed seeds (workload-0/1/2, cap 30, 5-ID×6 mix)
after the native-qualified failure-window collector repair.

## What ran

- Preflight: 2337/2337 frozen hashes verified (0 missing/mismatch), control
  state=run, pidfile absent, storage preflight green. One owner invocation
  (04:36:05, `owner_campaign.log`), no siblings, no retries, no renames, no
  process signals, source/tools/install/config/thresholds untouched.
- Terminal owner verdict **PASS / serial_case_ownership /
  DECLARED_CASES_FINISHED** (signals_sent 0 on all cases, campaign wall
  2361.2s). Cases: seed0 2/30 bounded stop (box3 standard prepare refused
  SEARCH_INCOMPLETE 294.3s), seed1 0/30 bounded stop (box1 large refused
  292.6s), seed2 2/30 bounded stop (box3 inch28 refused 298.8s); all
  capture_complete=true, missing=[], residuals_after=[].
- **Mandatory per-topic failure windows PASS in all three fresh worlds**: every
  case had an actual refusal and all five required topics show ≥12.78s pre /
  ≥27.87s post / max gap 0.318s around the refused stage (25.03s
  failure-stationary capture hold). Reference audits PASS complete (134/35/147
  raw files; seed1 contact not_evaluated — execution never reached — the
  pre-execution exception, not collision freedom). Frozen timing_report.py via
  production/run.sh run once per terminal case: exit 0, coverage complete,
  missing=[] in all three (timing-capacity-{0,1,2}.json).
- Owner PASS is list completion only. No physical-full, capacity, density,
  success-rate, arbitrary-mix acceptance or margin claim. GEN6 scoped three-box
  functional 3/3 remains separate qualified reuse; prior GEN6/GEN7 attempts and
  the engineering_preempted seed2 accounting stay preserved, unspliced. Global
  frame-27 remains pending.

## Result

- pass

## Pointers

- docs/status/evidence/final_qualification/20261119/claude_g8/ (REPORT.md,
  summary.json, owner_result.json, capacity-0/ capacity-1/ capacity-2/,
  timing-capacity-{0,1,2}.json, artifact_inventory.json, STOP_ACK.md)
- docs/plans/FINAL_QUALIFICATION_G8_20261119.md

## Documentation normalization

Root normalized role metadata/required sections after evaluator StopAck; the archived original is in `docs/status/evidence/final_qualification/20261119/role_normalization/`. Product results and historical evidence were not rescored.
