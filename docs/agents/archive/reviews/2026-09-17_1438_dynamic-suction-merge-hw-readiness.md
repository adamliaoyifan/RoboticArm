# 2026-09-17 -- Dynamic suction merge and HW readiness

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

ST-1/ST-2/ST-3 are not ready for direct merge to `master` or hardware execution. ST-1 remains `status: open` with a blocked Result at `5cc551183bb939b99a1047331c7fb57c5451ffea` because A5 real RGB-D replay has not run. ST-2 passed B0-B7 at `e9d34bcee27eceafc0fd52391566f3d3bca6aeaf`. ST-3 passed C0-C6 at `30e2f66b9b7fe0c19ef4ff3e3de8a7778c64cf39`, but C7 was deferred to the operator hardware session. The integration thread is still open and the plan requires A0-A5, B0-B7, C0-C7 and D0-D8 on one same clean integration revision.

Dry merge of `30e2f66b9b7fe0c19ef4ff3e3de8a7778c64cf39` into current local `master` (`e18ca08d453056eb2770373c551dec63d8abd32f`) in `/tmp/dyn_mergecheck_1438` failed with an add/add conflict in `src/luggage_planning/luggage_planning/eval/__init__.py`. Hardware readiness is blocked by the deferred A5/C7 real-cell evidence, open D0-D8 integration gates, and ST-3's recorded integration flag that hardware retries need task-state `/luggage/current_box` wiring before they can proceed past recovery.

## Pointers

- `docs/agents/discuss/2026-09-15_2157_dynamic-suction-st1.md`
- `docs/agents/discuss/2026-09-16_1021_dynamic-suction-st2-gen2.md`
- `docs/agents/discuss/2026-09-15_2158_dynamic-suction-st3.md`
- `docs/agents/discuss/2026-09-15_2158_dynamic-suction-integration.md`
- `docs/plans/dynamic_top_surface_and_suction_patch.md`
