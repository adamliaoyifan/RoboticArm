# 2026-10-17 -- Bounded local measured volume kernel and coverage replay

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

a3a4cd57 adds unwired local measured volume: at most1M whole ROI voxels inside usable hull,2000 rays/frame, unchanged LogOddsGrid policy, hits win, strictly increasing stamps, scene/mesh identity validation, transactional pre-commit failures/timeouts. Snapshot exports confirmed=false.46 combined tests and perception build pass; owner lifecycle/epoch/confirmation/service wiring remains required.

Actual20 captured frames replayed with exact-stamp TF and installed/captured-verified physical mesh into a503440-cell5mm ROI, x[.60,.745],y[-.2,.5],z[.53,1.15]. Diagnostic raw-ray rotating-stride schedule caps2000 before physical admission and differs from production admitted-ray sampling; recorded explicitly, no claim of unchanged workload.13.126s total,49076 free/454327 unknown/37 occupied. Padded-payload overlap within ROI has184464 cells:16485 free/167964 unknown/15 occupied. Thus local fine map does not yet establish required clearance; do not export it as owner-confirmed or admit original target. No online maps, shared scenes or motion changed. Next owner lifecycle integration plus measured coverage acquisition/diagnosis, preserving unknown refusal. Full goal and acceptance gates remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/local_depth_volume01/coverage.json`
- `docs/status/evidence/placement_prior/g1/local_depth_volume01/result.json`
- `docs/status/evidence/placement_prior/g1/local_depth_volume01/replay.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/local_depth_volume.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
