# 2026-10-17 -- Grasp offset propagation explanation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the requested design without changing product code or running motion. Screen candidate box-relative TCP transforms against the desired box placement and a private confirmed scene snapshot, then compose the selected transform with the measured pickup box pose. Preserve directed box axes and validated suction candidate identity. Use confirmed actual attachment for subsequent place planning. Rigid-tool screening is not whole-arm or full-route certification; an offset cannot repair payload collision at an unchanged box goal. Template precomputation remains provisional until actual dimensions, suction patches, start state and current scene are admitted.

## Pointers

- `docs/architecture/frame_contracts.md`
- `src/luggage_description/luggage_description/frame_transforms.py`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_contracts.py`
