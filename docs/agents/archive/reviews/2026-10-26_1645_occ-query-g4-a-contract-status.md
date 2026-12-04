# 2026-10-26 -- G4-A architecture and implementation boundary review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User requested explanation and discussion, not execution. Read-only source review of 7e0cf062 against frozen protocol 1c0049d4. No product edits, tests, ROS or simulation started. Reported 25 passing tests are component coverage, not evidence that the protocol's full A1/A2 matrices or remaining gates passed.

## Findings

- Original G3 failure: concurrent ROI 757-784ms exceeds 250ms max; wall minus thread CPU dominates. Same-process write contention is the leading explanation, not unique proof of GIL ownership. G4 separates the read process, not the occupancy algorithm.
- cargo_query_export.py:115-142 offer_committed synchronously invokes encoding and file publication. No bounded background offer queue exists here yet. Direct store-hook integration would put export work on the caller's critical path; the frozen contract requires reference-only bounded offer and asynchronous publication.
- cargo_query_export.py:190 and 261: commit_monotonic_ns is sampled during publication; head is written after publication, not independently from latest committed owner state. It cannot yet measure actual commit-to-visible latency or represent a live head while export stalls.
- cargo_query_replica.py:51-95 does not read head/control freshness. seq <= current returns READY before checking producer incarnation or same-seq checksum; a restarted producer with a lower seq can leave the old snapshot READY. This is a source-level counterexample, not a newly run experiment.
- Publisher keeps two entries only in its in-memory _published list; object/generation reclamation with active reader references is not implemented. This does not prove bounded storage. Replica loads all referenced objects using read() and reconstructs a snapshot each time, not a demonstrated readonly mmap/reuse path.
- owner.json is released only by close(); constructor refuses any existing owner file. Crash recovery needs ownership-safe stale-lock handling. _recover reads published.json as a manifest even though _atomic_pointer writes a pointer object, so recovery must resolve the pointer first; restart success has not been demonstrated.
- Replica exposes separately assigned snapshot/manifest/state, not yet a thread-safe immutable registry publication interface. ROS integration must establish single-generation reads, token invalidation, bounded resync and ACK/reference lifecycle before concurrent service use.

## Acceptance Boundary

Implementation steps called A1/A2 in progress reports are not identical to acceptance gates A1/A2 in protocol section 7. Remaining evidence includes full codec matrix, incremental boundary repetitions, sessions/1000 updates x3, receiver kill x9, transport faults x60, restart/reset x9, concurrent representative ROI P95/max 100/250ms, commit visibility 1/2s, write P95 ratio <=1.10, RSS/resource caps and instrumentation overhead. Untested is not failed, but is not passed. G4-B and n=3 remain unproven.

## Pointers

- /tmp/elfin-occ-query-g4-dispatch-plan/docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md @ 1c0049d4
- /tmp/elfin-occ-query-isolated-g4-a/src/luggage_perception/luggage_perception/cargo_query_export.py @ 7e0cf062
- /tmp/elfin-occ-query-isolated-g4-a/src/luggage_perception/luggage_perception/cargo_query_replica.py @ 7e0cf062
- docs/agents/discuss/2026-10-26_1227_occ-query-g4-a-isolated-core.md
