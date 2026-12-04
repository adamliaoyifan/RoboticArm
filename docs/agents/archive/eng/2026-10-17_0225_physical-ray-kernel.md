# 2026-10-17 -- Identity-bound physical ray admission kernel

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

14193248 introduces an unwired owner-side physical-boundary admission kernel. Physical hit must match scene/mesh/ray identity; missing hit refuses, invalid or mismatched hit errors. Retains aperture entry and short-return/through-wall safeguards. Truncates at nearer measured/physical surface before clipping usable volume, avoiding subtraction from inset semantic boundary. Existing online caller remains on original path.27 behavioural/legacy depth-ray tests and perception build pass.

Offline exact-stamp replay of48 sampled actual near-back rays with captured scene mesh: at5mm diagnostic resolution old admission accepts0, new accepts45. Remaining3 returns overshoot first physical hit by38.9–39.5mm and remain refused. At50mm both accept48. No synthetic probe ray enters occupancy, no grid or scene changed.45 accepted rays do not prove a continuous volume or route. Evidence script/CDRs/bag hashes preserved. Next authoritative mesh provider and bounded local owner representation/query must be implemented and measured before online adoption; original-target/F2/F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/physical_ray_admission01/summary.json`
- `docs/status/evidence/placement_prior/g1/physical_ray_admission01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_ray_admission01/replay.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/depth_physical_boundary.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
