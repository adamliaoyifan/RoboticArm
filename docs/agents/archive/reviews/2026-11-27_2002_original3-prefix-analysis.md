# 2026-11-27 — Original3 completed-prefix analysis

- role: reviews
- agent: codex-prefilter-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

Analyzed only the first two completed original3 boxes. Both Prepare requests
spend about 545 seconds after first certification and end at 32 branches;
carry connection dominates. Box2's final winner appears at request second99.733,
followed by 497.138 seconds with no winner change. Geometry ranking stays
unchanged for box2; only planned duration improves. Box1 shows mixed geometry
ranking changes and shorter planned duration. Two box1 prefilter refusals skip
native candidate credits, while box2 has none.

Bound both completed digests to all 131 stable Execute-owner plan copies and
matching Prepare geometry. Nominal XY separation at issued settled targets is
96.075973mm. This is distinct from the ownerless occupied-grid score and does
not establish the physical post-settle mesh gap. New analysis artifacts preserve
input snapshots/hashes, reuse existing helpers, and reproduce byte-identically;
three interval controls pass. No frozen file change, full metrics read, native
call, live intervention or wait for the third box.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_original3_prefix/README.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_original3_prefix/result.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_original3_prefix/analyze_prefix.py`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
