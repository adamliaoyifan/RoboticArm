# 2026-10-16 -- Exact read-only volume snapshot wired to prior

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Isolated commit 7b61aab3 adds GetCargoVolumeV2 owner endpoint and exact-revision
prior read, with acquisition/scene/hull/grid/confirmation matching. All map
services now share a mutually exclusive callback group; sensor buffering and
TF continue independently. Read never mutates or confirms occupancy. Private
scene uses active unknown/occupied vertical voxel runs, preserves free gaps,
static world and existing margins (inflates all three run axes). Bounds: one
million cells and 20,000 obstacle runs. No silent online fallback to columns.
The 2D surface remains the support/candidate interface.

Validation: 57 prior tests, 13 real ROS owner service tests, plus 2 focused
volume service tests including inflight integration/read serialization pass.
The latter holds integration open, proves snapshot request cannot finish,
then verifies stale revision refusal after mutation. Three-package build and
final two-package rebuild pass. Exact replay-grid conversion preserves all
13,596 blocked active voxels and 20,604 free voxels as 1,993 vertical runs.
This conversion test uses explicitly synthetic join labels, not online adoption.

Initial test/build issues (pytest plugin duplicate module collection, changing
an existing copy install to symlink install, and a malformed service call from
editing) were diagnosed and repaired before successful validation. No simulation
or physical motion this turn. Worktree clean after commit. Native collision
request replay with new geometry and full pick/place/performance remain next;
CORE/F1-F3 are not complete.

## Pointers

- `docs/status/evidence/placement_prior/g1/volume_snapshot01/manifest.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/volume_runs_verification.json`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_msgs/srv/GetCargoVolumeV2.srv`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
