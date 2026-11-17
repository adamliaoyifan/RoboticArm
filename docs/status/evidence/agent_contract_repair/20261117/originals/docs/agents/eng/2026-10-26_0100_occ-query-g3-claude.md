- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: QUERY-ONLY-INTEGRATION
- base_revision: 26339903 (product afadb525; takeover of 3621419c line)
- plan_revision: 26339903
- started_at: 2026-10-25T23:12:00+08:00
- completed_at: 2026-10-26T02:50:00+08:00

## Summary

OCC query G3 takeover (Q-20261025-5). Handoff barrier resolved (write_matrix_03
processes exited on their own, verified; user directed not to wait on dead
PIDs). Delivered, all in the isolated worktree agent/eng/occ-query-index-g3-claude:
(1) P1 ROI block pruning 27f6e8f2 -- intersecting_block_ids coordinate-range
selector with exact-test preservation, oracle (6 tests incl. brute-force AABB
survivor equivalence on 1000 seeded grids + edge shapes) + all 18 existing
contracts green (one wiring draft lost the instance filter on region=None and
was caught by the existing contract tests -- kept as sentinel). (2) P0
attribution 98431b20 -- mutually-exclusive stage spans (closure <=0.66 ms) +
registry lock wait/hold spans + same-binary A/B toggle: pure query 8.6-9.1 ms
median, pruning saves 0.7-0.8 ms median (real, secondary); publish lock hold
0.42-0.56 ms with zero waiters. (3) D1 same-request account 90f789ca under
the REAL 30k INTEGRATE_VIEW write stream -- the user-required four-way
attribution CLOSED: slow requests (771/784/757 ms worst, 0/5/20 boxes) are
668-695 ms of thread-not-scheduled inside the pure-query segment with a write
in flight (writer's CPU-bound python phases hold the process GIL; convoy --
in-flight requests sometimes stay fast during GIL-releasing numpy phases);
compute unchanged (26-76 ms), lock wait <= 1 us even under the real write
stream, transport/CDR residual 22-85 ms constant (labeled, never estimated);
GC <= 47 ms overlay. Harness fix on record: completed-only write windows
systematically missed the contention; in-flight register added.

## Acceptance gates: NOT RUN, honestly failed-by-representative-group

Per plan §7 (representative group failing -> do not burn the full matrix):
D1 slowest requests 771-784 ms exceed the ROI max gate (250 ms) with pruning
active and the real write stream at ~0.37 Hz (formal load is 2 Hz -- the
formal gate would fail harder). The root-cause fix surface (GIL contention
between the main OCC write computation and the query service sharing one
process) is OUTSIDE this unit's frozen whitelist (executor topology / write
worker / GC policy all forbidden), so this generation CANNOT reach the gates
within its authorization.

## Result

- blocked (named external decision, plan §5 terminal clause): the user must
  pick the fix direction via a separate unit -- (a) query service in its own
  process [needs topology authorization], (b) writer python-phase chunking /
  GIL yielding [write-path authorization], (c) query-path GIL resilience,
  e.g. batched-numpy restructuring that reduces GIL round-trips [inside the
  query whitelist but a design change warranting explicit sign-off].
  Everything deliverable within this generation's authorization is delivered;
  full matrix stays parked; baseline b33dda91 remains the deployed reference.

## Verification

- 24 tests green (18 existing contracts + 6 pruning oracle) on every commit.
- Evidence: docs/status/evidence/occ_owner_b1/occ_query_index_g3_20261025/
  (HANDOFF.md, p0/ROI_CAUSE.md incl. D1 section, roi_cause_b{0,5,20}.json,
  d1_b{0,5,20}_writer_v3.json, d1_smoke_nowriter.json).

## Pointers

- docs/agents/discuss/2026-10-25_2305_occ-query-concurrency-g3-claude.md
