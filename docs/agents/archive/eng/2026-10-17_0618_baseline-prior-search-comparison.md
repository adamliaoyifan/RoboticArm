# 2026-10-17 -- Native baseline search compared with captured prior

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn added native counter evidence (progress). This turn ran the missing baseline ComputePlacementV2 then Select using the repaired dense second-box capture, actual attachment and identical clean f9e5ecfc runtime. Native planning succeeded in 58.000330309 seconds, preserving physical/map context. Fifteen attempt rows include seven NO_FEASIBLE_ROUTE, seven CARTESIAN_FRACTION and one OK. Boundary counters: 1227 refinements, 39 move_group, 19 Cartesian. Prior diagnostic succeeded in 3.873298488 seconds, one OK row, 161 refinements, two move_group and six Cartesian calls. Both retained eight-edge certified route evidence; no motion occurred.

The selected box goals differ: baseline container position [0.480,0.115,0.6387699600428662] at yaw pi/2 versus prior [0.355,-0.210,0.6387699600428662] at yaw zero. This supports further candidate ordering/screening investigation, not a same-goal solver speedup or formal efficiency verdict. Both arms use an actual grasp originally chosen with prior, which also limits end-to-end baseline interpretation. Baseline parameters are explicit diagnostic configuration (hull_margin 0, min_support_ratio 0.6, top_n 2000, atlas disabled), not asserted hardware deployment settings. Native failure boundaries and rows remain preserved. Audit rehashed all input artifacts, checked clean matching revisions and common input equality; result is not_evaluated. Captured prior excludes preparation/cache time. No production code changed this turn.

Owned baseline process exited zero, callback shutdown completed and dedicated-domain inspection returned empty. Full goal remains active. The benchmark currently schedules/analyzes only; complete native paired collection, functional_replay entry point, formal functional gates and full internal counters remain outstanding.

## Pointers

- `docs/status/evidence/placement_prior/g1/work_counter_baseline01/result.json`
- `docs/status/evidence/placement_prior/g1/work_counter_baseline01/client.log`
- `docs/status/evidence/placement_prior/g1/work_counter_baseline01/rows.json`
- `docs/status/evidence/placement_prior/g1/work_counter_comparison01/audit.py`
- `docs/status/evidence/placement_prior/g1/work_counter_comparison01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
