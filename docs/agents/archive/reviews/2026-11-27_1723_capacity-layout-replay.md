# 2026-11-27 -- O3 layout review and archived replay

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Independent read-only review found no confirmed blocking defect in the O3
selector/ranker/preparation/planner changes and focused tests. Reproducible G7
replay completed all nine independent decisions, 84 certified candidate scores
and 18 complete archived incumbent score/sequence comparisons. Two selections
change within the declared area preference bands, with explicit gap/area/time
tradeoffs. No physical capacity or stitched rollout claim is made.

## Acceptance

- Old selector/ranker bytes from each G7 source archive match build07 receipt;
  current source and installed helper hashes are pinned.
- Admission SHA identity is verified from its retained snapshot; all ReadSurface
  matches on map revision and geometry hash have identical columns. Snapshot and
  bridge ranking inputs agree for all nine maps.
- Every successful certificate is bound to exact timed legs and PLAN_READY CID.
  All 18 old incumbent events match each of 13 fields and final archived winner;
  all 84 scores match independently loaded old/current rankers.
- New winners remain stable across 144 deterministic arrival-order checks.
- Six independently run focused tests pass. Initial collection/configuration and
  replay failures are retained with the corrected command and scope.

## Risks

The 66 historical losing score vectors were not recorded by G7; those scores are
recomputed from exact retained input, not compared to nonexistent archived scores.
New selection changes two static decisions, including reduced free area and longer
historical trajectory duration in exchange for smaller neighbor gap. The earlier
prefilter may change future certified sets. Future placement capacity, physical
execution, throughput and reliability are not evaluated. No product file changed
in this subagent unit; root owns unified task lifecycle and integration.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/REPLAY_REVIEW.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/replay.py`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/replay.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/read_only_review.json`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md` @ `44596440bf00bef58232c8f0c57556c11317a378`
