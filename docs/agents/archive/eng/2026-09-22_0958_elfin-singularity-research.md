# 2026-09-22 -- Elfin S20 singularity methods research

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Offline URDF Jacobian scan of Elfin S20: offset wrist (J4/J6 parallel and 0.138 m apart at j5 = kπ, still singular), CAD-zero elbow stretch at j3 = 0, shoulder cylinder near r ≈ 0.18 m not r = 0. Packing hops stay well-conditioned; numerical near-zero σ lives on transit/place_exit. Wrist closed-form stays the only refuse gate with a measured false-reject gap. Elbow/shoulder closed-form and a min-σ post-check should log first, not refuse.

## Pointers

- `docs/agents/discuss/2026-09-22_0958_elfin-singularity-methods.md`
- `docs/status/evidence/singularity_research/2026-09-22_kdl_scan/RESULT.md`
- `docs/status/evidence/singularity_research/2026-09-22_kdl_scan/summary.json`
- `src/luggage_planning/luggage_planning/motion_executor.py` (`wrist_margin`)
- `src/elfin_description/urdf/S20.urdf.xacro`
