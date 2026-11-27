# 2026-11-27 — Seed0 terminal boundary and scheduler diagnosis

- role: reviews
- agent: codex-prefilter-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

Bound failed box-4 Prepare to 2204 native request/response pairs, 380 candidate
materializations and 25 carry branches, preserving 4432 input hashes. All 13
local candidates have valid pick/place paths. The 150 successful plane-IK
attempts each fail outside IK while inside IK succeeds; no aperture edge,
time parameterization or certificate is reached. Last-contact diagnostics
prove observed rejected collisions but cannot classify all IK failures.

Floor uses its phase branch quota 25/32 and switches upper at 195.890 seconds.
Upper reaches the total deadline without exhausting its retained stream, so
floor_continuation's not-stopped guard prevents resumption; seven reserved
branch credits remain. All 365 upper prefilter negatives are release overlap
against the third-box static model. Fifteen synthetic controls pass; all 365
negative requests and 378 diagnostic records replay exactly, with zero false
rejects on 13 captured local positives. No static-envelope reduction is justified.

Scene construction 906.929s, prefilter 121.817s and carry 138.747s are pairwise
disjoint; 872.773s of construction precedes rejected candidates. Native boundary
union 106.608s is nested in caller work and not added. Distinguished Python
phase-scene cloning from native cache hits. A faster clone is a measured-cost
repair direction, not a guarantee of more floor opportunity or a carry witness.

Preserved prior G7 terminal evidence (44 local failures, slots cap), documented
changed workload/measurements and avoided causal or capacity claims. Two final
aggregations are byte-identical. Only new analysis evidence was written; no
native/ROS/sim call or frozen modification. One delegated proof task initially
viewed sequence metadata in a broad launch-header read, disclosed it and used
none of it in any computation or online feedback. Its evidence-writer type
error and corrected output are both retained.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/terminal_analysis.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/phase_analysis.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/prefilter_proof/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/g7_comparison/SUMMARY.md`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
