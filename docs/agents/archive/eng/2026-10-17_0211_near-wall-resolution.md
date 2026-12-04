# 2026-10-17 -- Near-wall resolution sensitivity

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Extended offline depth inspector with bounded terminal-resolution probes and uniform grid counts, without allocating alternate maps or altering online policy. Ran four probes over the same20 measured frames. At50/20/5/2mm, grid counts are36k/549450/34753952/543030500; maximum free-end x is0.68246/0.71999/0.73872/0.74221m. Required payload+margin x is0.738108m, but a single maximum is not volume coverage. Near-back accepted returns drop from83935 at50mm to4045 at5mm (89715 coordinate-selected returns); finer resolution is not a straightforward fix and exceeds current million-cell contract.

Source establishes semantic usable hull is used as the closed-face depth-admission boundary, whereas scene config explicitly says semantic bounds do not generate physical mesh collisions. This motivates physical-wall/measurement comparison, not an unproven geometry correction. Next owner-side design must distinguish usable-volume clipping from physical-boundary evidence and evaluate bounded local refinement. No thresholds, runtime maps, scenes or robot motion changed. Original-target/F2/F3/performance acceptance remains incomplete. Syntax/diff checks and actual offline20-frame probes completed.

## Pointers

- `docs/status/evidence/placement_prior/g1/near_wall_resolution01/summary.json`
- `docs/status/evidence/placement_prior/g1/near_wall_resolution01/ray_probe02.json`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/scene_tf.yaml`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/inspect_depth_coverage.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
