# G5 startup repair generation 2 — aperture-derived camera intent

This prospective revision supersedes only the default view choice in G5_STARTUP_OBSERVATION_REPAIR_20261120.md. All capture, safety, verification, live-case, artifact and budget requirements in that plan continue unchanged. User authorized repair and optimization; no additional motion budget is introduced.

## Measured reason for revision

Offline FK of archived model 51df00b4 and the active site poses shows that both pickup_observe_sim and portal_observe_sim have downward optical axes. Neither central ray intersects the ULD bounding volume. See docs/status/evidence/g5_startup_observation_repair/20261120/site_views.json. A legacy name does not qualify an observation intent. Generation 1 must not be accepted as a completed repair on the strength of that name.

## Replacement default

For observed-only with no explicit views, execute one uld_aperture_aim intent. Obtain opening corners/normal from the active scene. Set camera optical axis through their centroid; choose the outside standoff from actual CameraInfo intrinsics so the aperture fits the image. This is a geometric proposal only, with no occupied/free assumption, future box data or simulated mesh input. Request collision-aware MoveIt IK for camera_depth_optical_frame using the actual current robot state, then pass its joint target through the existing MoveGroup full-route validation/execution with the request-local entire-ULD unknown-space guard. Refuse missing/invalid intrinsics, missing joints, unavailable/failed IK, invalid routes or absent observed map. No fallback declaration or guessed joints. Explicit model/scene-bound diagnostic views remain supported, at most three; the declared-empty default remains unchanged.

## Verification additions

Prove aperture-derived camera orientation and projections from active transformed corners, including asymmetric opening and measured off-center intrinsics; prove actual driver IK request/response -> guarded MoveGroup goal behavior and no motion on IK failure. Verify readiness-only emits no IK/view motion. Preserve all failed test controls. New live generation freezes this revised route; full coverage1 then original3 requirements and finite functional scope remain as in the original plan. Failure to observe enough usable space is observation insufficiency, not capacity exhaustion.
