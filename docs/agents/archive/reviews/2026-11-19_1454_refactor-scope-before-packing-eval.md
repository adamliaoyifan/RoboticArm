# 2026-11-19 -- Refactor closure before the next packing evaluation

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: REFACTOR-SCOPE-REVIEW
- revision: 34bd2bc6

## Summary

Recommend a bounded refactor closure before a new scored three-box run, not
completion of every structural suggestion. The original faef8b36 goal is one
packing execution owner, retained isolated pick/diagnostics, shared geometry and
controlled v1 retirement; it never required deleting all three interface roles,
net LOC reduction, a Ports/Session split or whole-tree formatting. User previously
deferred file splitting. No product edits, build/install or simulator in this review.

## Verified findings and corrections

- Existing uncommitted retirement is a real integration issue:37 tracked deletions
  now, including12 IDLs and the newly deleted gazebo typed-driver shim. Review and
  commit intended changes before a merge/reproducible qualification; never blanket
  stage unrelated work. Counts and previous merge-readiness conclusions are stale.
- G2 pending artifact has drift:25 modified protected files and1 missing in this
  snapshot, including installed resources/native library as well as comments.
  Its prior7,442-file zero-drift result remains historical, not current dispatch
  permission. G2 contract already has dispatch_ready=no/control=stop; no run starts.
- Runtime open resets flags only after multiple throwing operations. A direct
  method control confirms earlier refusal leaves prior released/owned/finalized
  flags and geometry. Runtime exception handling reads released. This is a state
  isolation defect, not proof of a physical mishap; fresh session/motion ownership
  gates limit the reachable failure consequences. Reset per-goal fields only after
  old ownership is discharged; never erase sticky unresolved transport/payload.
- check_issued(plan) sends self.message, demonstrated at the request boundary.
  Fix the misleading contract by verifying the supplied plan's association to the
  issued authorization, or explicitly narrowing the callback API; blindly replacing
  the retained authorization with a refreshed suffix can break intended ownership.
- The two MeasuredAttachmentProvider constructions are NOT redundant. Between
  them observation_current checks provider.max_age_ns under the initial admission
  window, then retention extends it for the action. A boundary control rejects the
  same stale observation under the first window and accepts it under the longer
  one. Preserve this two-stage decision even if allocation is later simplified.
- prepare_node._call does have a completion path: late cleanup sets consumed.
  Never-completing futures leave it busy intentionally; two existing controls prove
  no new acquire before late lease cleanup. Safe permanent-loss recovery is a
  separate ownership/reconciliation design, not an unconditional latch reset.
  A response recorded before a deadline refusal is a transport receipt, not a
  success verdict. Add explicit disposition telemetry if needed; do not drop it.
- B/C target adapters differ: synthetic non-quarter-turn yaw yields an invalid
  target verdict in requests but raises in BoundPlacementAdmission. Six read-only
  controls confirm this and the preceding boundaries. Centralize target decoding
  and an explicit rejection policy with tests before factory consolidation. Keep
  A's intentional geometry-free proposal role separate. Do not equate quaternion
  tilt tolerance with angular quarter-turn tolerance or silently retune numbers.
- The claimed zero cross-package private imports is obsolete: the current
  placement_frontier imports packing._default_params/_resolved_hull_margin.
  Public pure policy/surface interfaces are reasonable cleanup, with all active
  consumers migrated together and no extra permanent alias layer.
- scene_manager is NOT established legacy-only dead weight: auto_sync defaults
  true and builds the container mesh/static boxes/structure ACM at startup.
  Gating it off without another verified static-world owner risks native collision
  completeness. Waypoint gating remains a separate consumer/composition question.
- Five comment changes plus deletion of the unused gazebo re-export already exist
  in the working tree. Review those edits instead of applying them twice. Core
  planning.deploy.typed_driver_adapter still has active eval consumers.

## Recommended finite closure

1. Inventory and commit intended existing retirement/config changes with byte
   provenance; classify unrelated dirty edits rather than silently including them.
2. Behavioral controls and minimal fixes for per-goal initialization, explicit
   issued-plan association and consistent invalid-target rejection. Preserve RPC
   single-flight/late-result ownership and both observation-age windows.
3. Consolidate already-made comment/shim cleanup and focused public API names;
   remove only proven dead runtime slot_limit storage/validation, retaining the
   separately active prepare-side parameter. Update current route documentation.
4. Defer Ports/Session splitting, whole-tree formatting and total legacy deletion.
   Do not gate scene_manager; only gate waypoint after verified replacement/consumer
   tests. B/C factory consolidation is optional and must preserve capture/cache roles.
5. One integrated build/install receipt, affected behavioral suite plus full current
   offline gate, startup composition/preflight, then a new committed freeze and
   read-only Claude generation. Three-box result applies only to that artifact.
   Mixed capacity/performance remain separate product goals; old GEN5/6 passes
   cannot certify the subsequent packing-search changes (G1 product still fails).

## Verification

`scripts/production/run.sh python3 scripts/production/test_source.py -q` with
`test_review_controls.py` and the two named acquire/late-cleanup controls:
6 passed in.41s. All inputs synthetic except repository byte identity; no ROS graph,
controller, scene mutation or live execution. Source checks establish mechanism,
not complete consumer absence or real-world failure frequency. No new skill rule:
the existing regression-closure skill already requires these distinctions.

## Pointers

- `docs/plans/CALL_ROUTE_CONSOLIDATION_20261116.md`
- `docs/plans/HELPER_WIRE_RETIREMENT_20261118.md`
- `docs/plans/PACKING_SEARCH_EVALUATION_G2_PROPOSAL_20261119.md`
- `docs/status/evidence/refactor_scope_review/20261119/review_identity.json`
- `docs/status/evidence/refactor_scope_review/20261119/test_review_controls.py`
- `docs/status/evidence/refactor_scope_review/20261119/controls.xml`
- `docs/status/evidence/packing_search_optimization/20261119/repair_g2/REPORT.md`
