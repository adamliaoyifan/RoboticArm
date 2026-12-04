# S2 runtime acquisition-view evidence

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-EVIDENCE
- base_revision: 4fcdedbddfe38a8c36699c9ff5c445079b183c47
- authorization: active goal and confirmed decision-relevant pre-pick observation policy

## Boundary and interfaces

Add immutable raw acquisition/view records and a read-only GetPickupViewEvidenceV2
service. The query names domain digest, detection and generation; use the existing
perception acquisition history for exact lookup, never latest. Response includes
source integer time/optical frame, raw depth in millimetres with lossless original
encoding, actual instance region, region_source=instance_mask or detection_bbox,
effective rectified pinhole intrinsics and acquisition-time world_from_optical,
domain binding and digest. A successful response is evidence, not suction or
motion permission. No GT, sensor guessing, support filling or threshold changes.

Capture from the same exact joined inputs already consumed by the dynamic top
evaluator. Publish/export only after the measured domain/detection bind. Metadata
absence, unsupported payload, failed binding or resource refusal makes this
feature unavailable without invalidating existing quality output. Store view
bytes under a separate bounded history allowance (default16MiB transport memory,
not a motion-count default); trim optional views before disturbing quality
handoffs. Per-view serialized inputs cap8MiB. Duplicate reads do not renew time.
Conflicting data for one acquisition is refused, including changed view bytes.
Frozen long-lived quality retention continues to retain its existing samples;
the pre-pick view API uses the short handoff owner and does not extend retention.

## Acceptance matrix

Deterministic AND, once per case; not a success probability. All enabled tests
must pass, skips reported. Pure records and generated wire tests cover immutable
input copies, integer stamp/frame/intrinsics/TF round-trip, each supported depth
dtype, region provenance, zero/invalid depth preservation, digest corruption,
wrong acquisition/domain/instance/generation, missing metadata without quality
change, history expiry/identity revocation and view budget pressure retaining
ordinary quality handoff. Actual ROS client/server test queries original
acquisition after a newer publication, verifies raw payload identity, and checks
missing/expired/invalid source refuses with an empty response. No motion ports.
The actual detector/evaluator delegation test must demonstrate acquisition-time
metadata forwarding; actual evaluator export must bind it to the matching domain.

Run scripts/production/run.sh python3 scripts/production/test_source.py -q:
test_pickup_view_evidence.py, test_pickup_view_service.py,
test_suction_acquisition_history.py, test_directed_suction_quality.py,
test_detector_suction_boundary.py, test_frozen_suction_service.py.
New generated interfaces require production rebuild before these tests. Then
run the native preparation module with its existing installed executables and
fresh JOINT_ENDPOINT_EVIDENCE_DIR (domain175), proving ordinary whole-plan RPC
still works without this optional view metadata. Build/install checks verify
actual new generated service and installed module bytes. No Gazebo campaign.

## Evidence and revision

Use fresh s2_view_evidence_01 (and numbered retries) under
docs/status/evidence/loading_tolerance_go/20261113. Archive exact argv/env,
HEAD/dirty/source hashes and owned source, raw synthetic inputs, original CDR
requests/responses, stage/refusal traces and actual context/native teardown.
Use512MiB suite/64MiB failed case, no overwrite. Require source drift empty,
captured payload hashes exact and native exits0. Missing capture is incomplete.
Commit exact owned paths only; plans and session evidence stay local.

## Deferred

Gap probes, camera proposals, full robot view motions, association and active
recovery are subsequent S2 units. Configurable motion counts and production
default-after-measurement user ruling supersede the old fixed-two-view text.
No post-seal automatic replanning scope is inferred by this task.
