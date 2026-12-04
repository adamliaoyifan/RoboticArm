# 2026-10-17 -- Reject failed scene acknowledgements

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

The preceding turn produced native baseline evidence (progress). Investigating identical scene counters found that each successful run records 55 carrying world additions plus 56 unloaded world additions plus two payload mutations: 113. This counter excludes cleanup, live-payload detachment and other callers and increments after successful operations; it is not total service attempts. No initialization contamination was demonstrated.

More importantly, production PlanningSceneClient mutation methods return `(ok, reason)`, but five MoveItEdgeAdapter scene-update sites tested tuple truthiness. Injected `(False, 'injected rejection')` at removal, addition, live detach, attach and unloaded detach reproduced five failures before the fix. Commit 686e5c396484f3fdd8b86b663f3fa140af6c522d now unpacks each acknowledgement, refuses the edge immediately and preserves the reason. Scene preparation is inside the named failure handler, so no motion planner is invoked after its failure. Twenty-six focused regressions and build pass. The native clean success replay preserves the captured Select request, certifies all eight edges, and returns success in 3.917797230 seconds. Injected failure tests establish rejection behavior; the native run establishes only the successful update path.

No simulation or execution was launched. Replay exit zero, callback shutdown true, domains empty. Full functional and performance gates remain incomplete; no speedup or hardware deployment acceptance is claimed. Scene cleanup service accounting and complete service/internal solver metrics remain outside these partial counters.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_edge_scene_rejection.py`
- `docs/status/evidence/placement_prior/g1/scene_rejection01/before.log`
- `docs/status/evidence/placement_prior/g1/scene_rejection01/after.log`
- `docs/status/evidence/placement_prior/g1/scene_rejection01/build.log`
- `docs/status/evidence/placement_prior/g1/scene_rejection_replay01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
