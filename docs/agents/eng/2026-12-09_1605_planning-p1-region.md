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

## Current indexed-source deeper diagnostic

`profile_indexed.py` completed1024 prefilter bindings in34.064 s callback elapsed time (33.772 s cProfile total), under the120 s wall bound, with zero native calls and clean exit. Exact source hashes are in `indexed_deeper/generation_summary.json`; profiler output and selected function counts remain beside it. Both current frozen region indexing and region_key are active.

Selected cumulative profiler times (nested, not additive; cProfile function timings are elapsed attribution, not independently measured thread CPU): two region-index constructions0.05074 s;11,208 region calls0.05005 s, including region_key0.01665 s;1,024 prefilters6.194 s including1,531,904 overlap checks5.854 s;27,431 full ranking keys8.438 s, including5,701 component scans7.012 s;1,023 solution scores2.355 s. Ranking includes initial pool construction, so these totals are not exclusively late-prefix costs. Native scheduling was replaced by source draining and no certification claim follows.

The earlier stale-installed diagnostic reached411 bindings before interruption and had2,443,789 region calls101.105 s. This is qualitative evidence that the repeated scan path is absent in current indexed source, not a matched-workload performance comparison. No additional optimization was made. All diagnostic CPU work stopped; validator notified.

## Frozen AABB extent reuse -- separate commit 8f252355

Root authorized the measured prefilter follow-up. TargetSceneIndex computes immutable world AABB half extents once per frozen obstacle. Each prefilter call computes release/entry proof-box extents once. `_overlap` accepts these exact computed extents; broad-phase addition/comparison and all15-axis SAT arithmetic remain unchanged. No spatial index, result cache, candidate-order, score, admission, safety margin or budget changes. Architecture note and rotated/boundary behavioral controls accompany the change.

33 focused prefilter/preparation tests passed (`aabb_tests02.log`), including cached-versus-uncached complete results at rotated poses and nextafter boundaries; request-input reuse tests also passed (`aabb_reuse_tests.log`). Three alternating authentic150-candidate traversal pairs passed with exact ordered150 scores,165 admissions and3 batches (`aabb_traversal_acceptance.json`), retaining the previously documented complete-batch fixture scope. The baseline is the exact pre-change module saved as `prefilter_before.py`; source SHA256 is8ab60d649b86191a4fb0c6ccd1b8ad4d10c5a00baae07dccad4c7421deb77dd6. Both modes retain current indexed-source region_key. Median process CPU old9.202309 s, new8.880470 s (~3.5% lower).

Dedicated three alternating replays of all1024 authentic captured bound-target inputs compared every complete result exactly. Median process CPU old5.029715 s, new2.878514 s (~42.8% lower) in `aabb_microbenchmark.json`; fixture hash, individual rounds and baseline hash retained. This demonstrates local repeated-computation savings, not whole-run latency or success-rate improvement. No native calls; no CPU jobs remain. Root owns integration of8f252355 after1af2c291.
