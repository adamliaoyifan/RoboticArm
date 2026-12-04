# 2026-10-17 -- Physical back wall versus usable hull

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

df44f4bb adds read-only captured mesh inspection and near-back measured-depth percentile diagnostics. Nine positive-X rays through the captured8000-triangle container mesh hit x0.764870–0.765242m; semantic usable back plane is0.745m. Across20 recorded depth views, near-back return medians are0.761957–0.765866m, consistent with the mesh and not the semantic boundary. Thus shrinking the current terminal-band parameter also rejects legitimate near-back returns because closed-face validation uses the inset usable hull. This is a source-established mechanism supported by exact mesh/depth evidence, not permission to change calibration or mark voxels free.

Four behavioural ray-intersection tests pass (nearest positive/thin surfaces, parallel/missed/behind-ray rejection); actual captured mesh and20-frame inspections complete. No online scene, OCC or sensor policy changed. Next design owner-side separation of physical-boundary validation from usable-volume clipping, bind exact model/scene identity, preserve measured ray truncation and through-wall rejection, and evaluate bounded local resolution. Geometric probe rays must never enter online occupancy. Original-target/F2/F3/performance acceptance remains incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/back_wall_mesh01/summary.json`
- `docs/status/evidence/placement_prior/g1/back_wall_mesh01/result.json`
- `docs/status/evidence/placement_prior/g1/back_wall_mesh01/depth_comparison.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/inspect_boundary_mesh.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
