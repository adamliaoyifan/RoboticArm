# Call route consolidation: schema and ownership diff

- status: implementation_contract
- plan: `CALL_ROUTE_CONSOLIDATION_20261116.md` at `faef8b36`
- phase_decision: user confirmed settled measured support + release conservative enclosure

|Interface|Before|After|
|---|---|---|
|ComputePlacementV2 request|bare box_wdh, hash, revision|retain box_wdh as measured-only cross-check; add AttachmentGeometryV2 geometry and OperationMapSourceV2 map_source|
|ComputePlacementV2 response|nominal slot/candidates, map revision|same nominal poses; add geometry_digest, map_source, release_gap_m; exact frozen enclosure derivable without center remapping|
|BuildMotionSequenceV2|candidate_id exists; adapter chooses minimum rank|caller must supply selected candidate_id; keep IDL, certify joint legs under that identity|
|SelectPlacePathV2|already carries attachment geometry/source binding|retain wire; use common frozen geometry and motion ownership; independent planning only|
|ProbeMotionSegmentV2|typed local diagnostic|retain wire; diagnostic has no execution grant|
|Prepare/ExecuteJointOperationV2|complete plan and actual attachment binding|retain wire; add concrete geometry spatial admission before native candidate budget|

The O Compute adapter requires both geometry and same-snapshot map source.
The frozen G standalone adapter may temporarily accept its existing request
only under an explicit compatibility setting; it is excluded from O production.
All IDL consumers rebuild together. No V3, no nominal-as-envelope fallback in O.

Canonical ROS-free attachment records move below planning and packing to
`luggage_description.payload_geometry`. Existing planning import paths re-export
the exact same classes, functions and exception identity. The uncertainty
algorithm, values and digest recipe remain unchanged. Packing's
`PlacementGeometry` is an immutable read-only full transform view; its adapter
uses this canonical owner. There is no new packing-to-planning dependency.

|Capability|Unique core|Adapters|
|---|---|---|
|nominal support + release enclosure|SelectedPoseAdmission|placement_query, target/refresh/pre-release checks, ComputePlacementV2|
|uncertainty construction|payload_geometry.freeze_geometry|contact candidate / confirmed attachment owner|
|enclosure frame transforms|AttachmentGeometry.conservative_pose_at_box|packing view, aperture, scene and endpoints|
|local/connection/certification|existing native ports|whole operation and independent route tools|
|pick effects/retry|PickSession + typed ports|hardware pick-only tool|
|packing orchestration|JointOperationPreparation + execution owner|Prepare/Execute only|

## Confirmed extension: phased independent pickup (2026-11-16)

The user confirmed unloaded incoming planning before pickup and a new attached
exit after measured attachment. `BuildMotionSequenceV2` adds `geometry`,
`segment_proposal`, `budget_s`, and `debug_pose_name`; its response binds O
`map_source`, `geometry_digest`, and independent `certificate_ids`.

- `pick`: explicit measured candidate, three unloaded incoming joint legs.
- `attached_exit`: current full O/static scene, exact actual AttachmentGeometry,
  one straight departure. The owned scene body must match that geometry.
- `retry_reverse`: current unloaded scene after vacuum-off, recorded reverse
  target; generates and certifies a joint path rather than executing Cartesian.
- `named_pose`: isolated empty-arm debugging/observation motion to a configured
  joint pose; it cannot be used as a packing continuation.

The same private O snapshot, exact-model native IK, joint connection, timing,
static-scene admission and independent sampled collision certification ports
are reused. Cartesian phase proposals retain their tool-space straight line;
interpolated joint states must meet existing 2 mm / 0.02 rad FK tolerances.

`RefineSnapshotToolTargetV2` additionally carries optional `pickup_departure`
and `support_payload_id`. Both local IK and final ordered departure validation
use the existing native `PickupDeparture` policy. This is scoped only to the
identified pickup support/payload, with nominal support, non-worsening departure
and complete final clearance. It is not a new ACM relaxation for ULD/cargo/arm.

No inflation or release-height values change. The interface and algorithms
remain under verification; this section is not acceptance evidence.
