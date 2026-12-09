# 2026-12-09 -- bounded candidate computation profile

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

P1 delegated under the generation-3 planning closure umbrella. Isolated source change at `1af2c291` avoids full topology scoring when only floor/layer/depth membership is needed. Initial authentic frozen prefix produced 128 bound checks with zero native calls. Production planner was replaced by bounded candidate-source draining; this does not reproduce native scheduling or whole-run tail performance.

## Changed

`FrontierRanking.region_key` derives the identical first three fields directly; preparation classification uses it. Full ranking, candidate scores, admission and ordering remain unchanged. Tests cover both FrontierRanking and PriorityRanking, floor tolerance, depth and yaw; closest architecture document updated.

## Verification

32,455 captured real ranking results matched region_key exactly. Warm-cache CPU comparison: full key 0.81657 s, region key 0.01485 s; one local replay, not a controlled performance gate. `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=/tmp/elfin-p1/src/luggage_planning:$PYTHONPATH /usr/bin/python3 -m pytest /tmp/elfin-p1/src/luggage_planning/test/test_placement_frontier.py -q`: 21 passed. Earlier pytest discovery attempts failed because the globally autoloaded ROS launch plugin traversed unrelated workspace tests; these are retained in tests01–05 logs.

The 128-binding cProfile attributed about 7.3 s to initial ranking, 0.78 s to target prefilter, and 0.31 s to proposal solution scoring. Current fixture uses PriorityRanking; legacy remaining_space_quality was not invoked. The large recorded tail gap remains unassigned. A second capture saved immutable replay inputs/profile before ROS shutdown emitted `terminate called without an active exception`; capture artifacts are durable, but clean teardown was not demonstrated. Harness now joins the executor thread. Deeper bounded profiling is in progress.

## Pointers

- `docs/agents/discuss/2026-12-09_1537_planning-closure-g3.md`
- `docs/status/evidence/planning_optimization_closure/20261209/p1/`
- isolated worktree `/tmp/elfin-p1`, base `4c0af191`, change `1af2c291`

## Deeper profile and acceptance limits

Interrupted offline draining at 411/1024 requested bindings after approximately128 s. Durable cProfile shows 2,443,789 region classifications taking101.105 s cumulative. This is an installed-artifact finding: installed preparation still rescans all floor/upper slots inside target_groups, whereas source base4c0af191 already builds a frozen region index. `installed_source.diff` preserves this discrepancy; it must not be attributed to current source. Installed source hashes are pinned in region_equivalence.json. No further source indexing change is warranted from this stale artifact.

Three alternating old/new pure-region replay rounds completed, each32,455 ordered classifications, with exact expected result equality and identical ordered grouping/visit counts. This verifies region semantics and grouping, not full native-influenced candidate traversal. Full source whole-candidate/score/admission traversal acceptance remains root integration work; this evidence does not claim it. Both artifacts carry existing full ranking/admission unchanged, but source inspection is not an executed traversal gate.

## Completed bounded traversal acceptance

Supersedes the outstanding bounded-traversal qualification above. `traverse_fixture.py` imports the indexed source from `/tmp/elfin-p1` in both modes; old mode restores only the original `key(...,0)[:3]` classifier, new mode uses region_key. Three sequential alternating pairs (old/new, new/old, old/new) completed. Every run produced exactly150 ordered candidates,150 scores,165 admission results and3 complete batches; raw visit counts and selected batch records are identical. All imported preparation/ranking/batch source files and hashes are recorded per run. No native calls occurred.

`judge_traversal.py` reports pass in `traversal_acceptance.json`. Admission inputs and verdicts compare exactly; only replay_sha256 is omitted because the diagnostic replay object includes capture monotonic_ns. Candidate identities, complete bound-input digests, prefilter results, scores and batch order are included. Median process CPU old9.463981 s versus new9.299303 s; this is a small prefix improvement, not a whole-run success-rate or tail-latency claim.

Fixture scope: retain real scheduling/service clocks, but set candidate-source visit_s1200 solely in the harness so the existing raw-item bound closes each batch deterministically. Stop after the first complete batch crossing128 screenings (150 actual). Earlier fixed-clock attempts yielded zero candidates because real RPC deadlines expired during initial ranking; marked invalid and excluded. No product time budgets or scheduling settings were changed. Bounded acceptance is complete; root owns whole-chain integration.
