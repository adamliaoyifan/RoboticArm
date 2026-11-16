# Call route consolidation: schema and ownership diff

- status: implementation_contract
- plan: `CALL_ROUTE_CONSOLIDATION_20261116.md` at `faef8b36`
- phase_decision: user confirmed settled measured support + release conservative enclosure

|Interface|Before|After|
|---|---|---|
|ComputePlacementV2 request|bare box_wdh, hash, revision|retain box_wdh as measured-only cross-check; add AttachmentGeometryV2 geometry and OperationMapSourceV2 map_source|
|ComputePlacementV2 response|nominal slot/candidates, map revision|same nominal poses; add geometry_digest, map_source, release_gap_m; exact frozen enclosure derivable without center remapping|
|BuildMotionSequenceV2|candidate_id exists; adapter chooses minimum rank|caller supplies selected candidate_id; add phase/geometry/segment_proposal/debug_pose_name/budget_s and source/digest/certificates; unloaded pick, actual loaded exit, unloaded retry/named phases|
|SelectPlacePathV2|attachment geometry and surface revision, but no complete O provenance|add map_source/budget_s; return map_source/geometry_digest/certificate_ids; read-only shared-core planning; legacy instance/generation claims rejected by O (no live identity owner), excluded path hashes honored|
|ProbeMotionSegmentV2|typed segment only; joint probe could succeed structurally without collision certification|add optional geometry/map_source and bounded budget_s; return bound source/geometry/certificate; full native certification|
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

## Additional S3 boundary findings (2026-11-16)

Source review found Select's surface revision insufficient to bind O epoch,
configuration, validity generation and volume content. Probe lacked a geometry
and map input entirely. The additional fields above close those gaps rather
than preserving a second G/segmented implementation as O's default. All changed
IDL and consumers rebuild together. Frozen G continues only behind explicit
legacy registration; its retained schema dependencies are not a second O route.

`standalone/context.py` owns capture/recheck, `standalone/payload_scene.py` owns
the exact one-body scene replacement, and `standalone/ports.py` composes the
existing native ports. The independent Build adapter uses those same modules.
`joint_operation/place_targets.py` supplies identical settled/release/entry/exit
targets to whole-operation and independent Select. No geometry growth,
clearance, heading priority or Atlas policy is changed here.

The native local transport remains CheckGraspLocalPaths, preserving the 63
original requests. Its new Python place-only evidence view validates the place
branches without demanding an unused pick branch. It disables the unused
pickup-support descriptor; the actual place path still needs full-scene native
checking and independent timed certification. Select returns hypothetical
release/retreat paths as diagnostic evidence, not barrier execution authority.

Map bindings compare planning content while retaining original evidence age.
Repeated observation IDs alone no longer reject. Full content, epoch,
configuration, validity and initialization identity still must agree.
