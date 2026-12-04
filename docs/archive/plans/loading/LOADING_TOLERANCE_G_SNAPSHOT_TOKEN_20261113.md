# G surface/volume single-token snapshot repair

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-TOKEN
- status: draft, not dispatched; parent S2 completion is still required before S3 dispatch
- source_review: 372fc11d

## Source-established problem

placement_planner_node.py _grid_g_snapshot_compute retains one surface token,
but the first dense request uses use_current=True and omits it. Later pages use
the surface token. If current G changes between reads, identity checks refuse
rather than silently mixing maps, but the valid retained snapshot is wasted.
Existing scripted test explicitly expects that wrong first acquire. Dense export
exists; missing dense capability is not the issue. G actual MapQueryService._open
already accepts one retained token plus full expected identity.

## Change

Use the surface token and all epoch/revision/content_digest/voxel_digest/schema
fields for every dense page, including the first. Require returned identity and
token continuity, and release the original handle once in finally. No retry into
current, conversion of unknown to free, source resolution, fusion, mapper filter,
confirmation policy or plan admission change. No claim of complete G execution.

## Decision-complete unit acceptance

Run each deterministic conformance unit once, AND over units, no reliability gate.
- Existing scripted whole-volume assembly/transposition/unknown/mismatch cases pass.
- Every page and release use exact retained identity/token; only the surface query
  acquires current. A different returned token is a named refusal.
- Actual OccupancyMapStore + MapQueryService and generated serialization: capture
  surface, change current occupancy at same epoch, read dense using held source.
  The consumer must return original source revision and original known-free state.
  The prior implementation must refuse/misbehave for this case; demonstrate that
  sensitivity before changing product code, preserving the failed result.
- Expired/invalid token refuses even if a valid current snapshot exists. No hidden
  reacquire; current remains separately available for a new explicit computation.
- Capture real request/response/identities/token hashes and verdict, including
  original versus current states; source scope is generated service boundary,
  not a running ROS graph or G robot execution.

## Procedure / evidence

Freeze own diff and all source hashes before each run. Existing
scripts/production/run.sh + test_source.py on
src/luggage_packing/test/test_placement_grid_g_snapshot_compute.py and
src/luggage_perception/test/test_cargo_map_query_service.py. Add focused
producer-backed tests alongside the consumer tests; use the real mapper/store,
no sensor GT. Preserve initial expected-failing reproduction, <=64MiB/unit,
<=512MiB suite; write under loading_tolerance_go/20261113/g_snapshot_token_*.
Never overwrite runs. Require behavioral outcomes, generated CDR integrity,
explicit incomplete for absent expected boundary evidence, zero source drift.
Commit owned source/tests/closest cargo-grid contract only. Build/parity checks
must include actual installed placement executable. Whole G prepare/execute,
backend-neutral identity and common ingress remain in later S3/S4 work.
