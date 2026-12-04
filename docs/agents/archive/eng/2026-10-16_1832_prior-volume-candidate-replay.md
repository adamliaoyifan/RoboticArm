# 2026-10-16 -- Native voxel replay still rejects complete rigid assemblies

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 14ba3db3 adds a no-ROS native checker and reproducible saved-candidate
replay. Preserved all 24 real requests' TCP, payload transforms and dimensions;
only compared old private column scene versus diagnostic reconstructed voxel
scene. Both modes reject all 24 endpoints. The previous 2400 free contact points
were insufficient evidence for whole-shape clearance; different parts still
intersect unknown voxel obstacles and their unchanged configured margins.

Bounded competing-explanation probe: same first three measured grasp relations
and box dimensions, nine new hypothetical container XY targets (-.3/0/.3 by
-.6/-.3/0), floor-supported Z. All 27 endpoints still collide, including payload
and tool. These are explicitly new targets, not historical exact-request replay.
No box geometry or suction authority was substituted. Existing 0.05m margin
was retained. No native full arm/path certification, motion or simulation.

Next prioritize additional observation viewpoints aimed at blocked payload/tool
regions, then acquire real owner data and retest; candidate sorting alone is
not supported as the fix. Retain unknown-space refusal. The new 3D interface
is necessary to retain free intervals but has not demonstrated functional
placement or efficiency improvement. CORE/F1-F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/volume_candidates01/result.json`
- `docs/status/evidence/placement_prior/g1/volume_candidates01/native.log`
- `docs/status/evidence/placement_prior/g1/volume_target_probe01/manifest.json`
- `docs/status/evidence/placement_prior/g1/volume_target_probe01/result.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/replay_volume_candidates.py`
