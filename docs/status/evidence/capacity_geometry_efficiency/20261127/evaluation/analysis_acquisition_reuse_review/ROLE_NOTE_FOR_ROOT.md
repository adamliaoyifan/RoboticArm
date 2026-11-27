# 2026-11-27 -- Immutable pickup acquisition reuse review

- role: reviews
- agent: codex-prefilter-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only review finds a narrow no-new-IDL design feasible: cache validated
immutable PickupViewEvidence inside its exact original Entry, within existing
TTL/bytes, while forwarding and checking fresh RetainSuctionObservationV2 camera
availability at every cached acquire boundary, preserving existing current checks.
An earlier retain response is not an acquire lease. Today's quality-only
_current is insufficient because optional camera bytes can be evicted while
quality binding remains valid. Same frozen binding cannot legally replace its
camera bytes, supporting reuse conditional on fresh availability. Eight existing
producer behavior controls pass; consumer cache and performance remain untested.
No product/tool change, ROS/native call or future sequence read. Root subsequently
authorized committing only this new evidence directory.

## Pointers

- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_acquisition_reuse_review/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_acquisition_reuse_review/producer/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed1_terminal/result.json`
