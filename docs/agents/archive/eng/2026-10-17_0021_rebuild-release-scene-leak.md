# 2026-10-17 -- Carrying rebuild release-scene leak

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

At 8342ccc, both boxes in retain_measure_cycle01 acquired measured geometry and adopted prior. First completed placement/OCC; second picked but planning failed. Exact captures show its first INSERT completed (fraction 1), then certification rejected an interior portal-transit sample for elfin_link2/cert-payload contact. Rebuilt INSERT returned 0.5555555555555556. The rebuilt scene contained an additional route-released-box left by hypothetical unloaded retreat planning. It duplicated the still-held box. Adapter transitions added objects without removing obsolete owned geometry.

Offline counterfactual checked the eight saved successful INSERT knots against the captured rebuild scene: four collided with b-payload/route-released-box. Removing only that hypothetical released box yielded zero colliding knots. This is diagnostic, not continuous path certification.

Repair f6f9340c040bafcdf18afe0ad2dd7883f464944d removes only obsolete adapter-owned world objects on scene transitions, preserves prior cargo/unrelated objects, deduplicates ownership tracking, and refuses a failed removal. Added carrying/unloaded/carrying and removal-failure/retry behavioral tests. Eight scene transition/isolation tests plus eighteen offline adapter tests passed; the new transition regression fails against the old implementation. Planning build and diff check passed. Exact replay harness now accepts a selected later Select with explicit matching surface and scene.

Clean-revision isolated second Select replay passed full eight-edge certification in 12.185 s. It actually rejected an initial interior collision and rebuilt successfully (route_build_count=2), covering the repaired path. Captured robot model hashes match. No execution or Gazebo; domain 8 empty after owned teardown. This is not hardware F2, scored F3, or performance evidence. Next: two-box unscored functional execution, then remaining original acceptance gates and paired performance; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/retain_measure_cycle01`
- `docs/status/evidence/placement_prior/g1/rebuild_scene_leak01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/rebuild_scene_native01/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `/tmp/elfin-placement-prior-g1/tests/st09_parallel/B/test_scene_rebuild_transition.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
