# 2026-11-29 -- Search retention mechanism review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Resource limits, exact attempt deduplication and useful validated witnesses remain justified. Per-event full-graph traversal and indefinite in-memory failure history are not required. Recommend separating bounded useful-result storage, compact exact attempt ledger and durable replay evidence; insertion/removal accounting over immutable ownership units, with bounded diagnostic audits. No implementation or live campaign resumed in this review.

## Findings

At fdecaf3e, connection.py rejects failed responses containing path points and otherwise returns empty GeometricConnection. Therefore current data does not establish that failed connections retain full paths or OMPL trees. SearchSession retains all WorkOutcome payloads and metadata; successful local connections can remain even when the overall candidate fails. Active consumers and incumbent dependencies must be respected. Previous partial reconstruction cannot quantify all payload ownership in the original heap.

Failed attempt summary needs exact input identity, seed/budget, processed scope, reason and evidence reference. Timeout is not infeasibility. Verified partial branches may remain useful despite overall timeout. Cache eviction cannot remove protected execution dependencies or turn evicted/unattempted branches into rejection. Exact attempt ledger requires its own bound/admission rule; simple LRU eviction must not silently restart exhausted attempts.

## Established patterns and caveats

- cachetools: fixed-size eviction caches, size evaluated on insertion, mutable-value and thread-safety caveats. Apply ownership-aware byte sizing including metadata, not raw default value-only sizing. https://cachetools.readthedocs.io/en/latest/
- MoveIt TrajectoryCache: configurable insertion/pruning/ranking, default best execution-time policy; ignores collision/scene constraints, hence proposal source only with current validation here. Rolling documentation does not establish installed Humble availability. https://moveit.picknik.ai/main/doc/how_to_guides/trajectory_cache/trajectory_cache_tutorial.html
- OMPL RRTConnect: clear/freeMemory and repeated solve without clear; planner search state is distinct from every rejected attempted trajectory. This is a lifecycle pattern, not proposed shared-tree implementation in this scope. https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html
- rosbag2: bounded circular snapshot capture; existing recorder and local tiered evidence contract should be reused, with replay-critical scene/input identity preserved separately from lossy ring history. https://github.com/ros2/rosbag2/blob/humble/README.md

## Pointers

- docs/status/evidence/search_accounting_diagnostics/20261129/REPORT.md
- build/agent-worktrees/search-accounting-20261129/src/luggage_planning/luggage_planning/joint_operation/connection.py
- build/agent-worktrees/search-accounting-20261129/src/luggage_planning/luggage_planning/joint_operation/search_session.py
- .cursor/rules/debug-evidence.mdc

## Follow-up: converting failure traces into experience

User asks to use failures as actionable experience rather than accumulating trace. Current SearchSession suppresses identical attempt keys and reuses valid exact witnesses; inspected SearchSchedule uses fixed credits/deadlines and rotation, with no failure-derived strategy utility model. Therefore it is inaccurate to say failures currently have zero effect, but raw trace is not itself an adaptive policy.

Recommended extraction: exact validated invalid edge/state -> scene/tool/payload/checker-bound rejection certificate; IK seed/solver timeout -> bounded attempt/progress record, never reachability rejection; repeated strategy cost -> bounded ranking statistics with count and uncertainty, retain exploration; valid partial branches -> useful witness cache. Distinguish explicit collision from timeout and backend error. Timeouts under expensive accounting are censored by implementation overhead and must not train permanent geometric exclusions. Unknown cause stays unknown. Across changed scenes only proposals/preferences transfer until revalidated. Memory/scan optimization and scheduling-learning experiments must be isolated so attribution remains possible.

Established references: LazyPRM deletes invalid graph edges/states and searches alternatives (https://ompl.kavrakilab.org/LazyPRM_8cpp_source.html); Thunder stores experiences in a sparse graph rather than redundant individual paths (https://arxiv.org/abs/1410.1950, https://ompl.kavrakilab.org/classompl_1_1tools_1_1Thunder.html). These support the design direction, not plug-in suitability or success-rate claims in our dynamic payload cell. No implementation or simulation resumed in this follow-up.
