# 2026-10-16 -- Exact 3D replay isolates conservative projection collisions

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 73be28d6 extends offline depth replay to reconstruct owner voxel states
with the same hull, 0.05m resolution, ray cap 2000 and three actual acquisitions.
All three unknown ratios match online results exactly; reconstructed surface
counts also match (1170 unknown / 30 free). Top voxel layer has 1170 active
unknown cells, so every active column remains unknown despite measured free
space at lower heights. This is source-established projection behaviour, not
TF or replay mismatch.

Mapped all recorded private-OCC collision contact positions back to the exact
reconstructed volume: 2400/2400 are in FREE voxels (2304 elfin_link6, 96
suction_panel). Contact-point classification is not full-shape/path clearance.
It establishes an actionable loss of information in full-height unknown-column
collision screening. No safety policy relaxed, no simulated or physical motion.

Implementation direction: keep surface_v2 as support/candidate contract; add
owner-side read-only dense 3D snapshot with frame/geometry/map revision,
acquisition/confirmation identity, explicit active mask, voxel origin/resolution
and x-fastest storage. A consistent owner snapshot must serialize with all map
mutations (existing depth integration lock alone is insufficient). Prior must
join exact surface and volume identities and build private obstacles from
occupied and unknown active voxels, preserving free intervals and static world.
Never publish scenes, commit maps or treat unknown as free. Bound payload and
scene object count; test stale joins, concurrent mutation and swept-shape
unknown-space refusal. This interface is not yet implemented or adopted.

CORE/F1-F3/performance remain incomplete. Next work is volume snapshot contract,
atomic owner export and prior private-scene adapter, then replay same failed
queries before spending another simulated cycle.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/volume_replay.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/volume_replay.npz`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/volume_replay_verification.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/contact_volume_diagnosis.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/inspect_depth_coverage.py`
