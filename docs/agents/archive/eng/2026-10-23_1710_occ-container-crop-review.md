# OCC container clipping inspection

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Inspected integration worktree at 86565812. Node transforms timestamped cargo points into container_link before integration; map allocation uses configured inner dimensions/floor/ceiling. Mapper rejects points outside enclosing AABB and rejects inactive hull voxels. Hull active mask tests cell centers, not exact point inclusion at chamfer boundaries. Upstream point array is not explicitly cropped to the full hull before downsampling: node only applies floor+5cm Z minimum; apply_integrate finite-filters/downsamples then integrates. Therefore bounded map storage must not be described as a fully cropped source cloud. Exterior endpoints may contribute interior free-space ray evidence; any future point crop must preserve separate clipped-ray semantics. No product code changed in this inspection.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/cargo_volume_mapper_node.py` lines 147–173 and 440–455.
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_volume_mapper.py` lines 242–260 and 445–497.
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_view_integration.py` lines 254–297.
- `/tmp/elfin-master-pack-baseline-g3/docs/architecture/container_geometry.md`
