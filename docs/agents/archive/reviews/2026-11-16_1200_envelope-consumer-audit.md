# 2026-11-16 -- Box envelope consumers and alignment gaps

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source audit at HEAD 632a794c plus existing diagnostic-only dirty changes. No behavior changes or runtime qualification. Found the unified AttachmentGeometry/AttachmentGeometryV2 contract, a conservative-size path in the segmented adapter, and nominal admission paths in current joint operation. These are distinct entry paths, not evidence that the old adapter is invoked by current three-box runs.

## Contract

`planning_contract/attachment_geometry.py:AttachmentGeometry` holds measured_dimensions_wdh, t_tool_box_translation/quaternion and conservative PayloadEnvelope. `PayloadEnvelope` holds conservative dimensions, tool-frame pose, uncertainty limits and nominal digest. `freeze_geometry()` is the constructor; `build_envelope()` applies size growth, yaw range and positional bounds. `AttachmentRecord.collision_envelope` carries the same envelope after attachment; `AttachmentGeometryV2.msg` transports both geometries and bindings. A dimensions tuple alone does not describe the same geometry without pose/frame and grasp relation. Never re-expand a conservative result.

## Direct consumers

Paths below are relative to `src/luggage_planning/luggage_planning/`.

| Module | Function | Use |
|---|---|---|
| planning_contract/attachment_geometry.py | freeze_geometry; conservative_pose_at_box; box_pose_at_conservative | Construct once; transform envelope and nominal poses |
| planning_contract/payload_envelope.py | build_envelope; collision_payload | Build bounds; select attached collision geometry (legacy nominal fallback exists) |
| attachment/attachment_geometry_transport.py | geometry_to_message; geometry_from_message | Serialize and validate shared geometry |
| attachment/attachment_frame_adapters.py | _encode_measured_attachment | Construct geometry from measured attachment at boundary |
| attachment/attachment_provider.py | record_stationary_attachment; _record_attachment; _invalidate_record | Bind, validate, retain envelope in attachment record |
| joint_operation/candidates.py | centered_ranking_geometry; candidate_for_contact | Proposed ranking geometry; actual directed-contact geometry |
| joint_operation/scenes.py | build_operation_scenes; validate_phase_payloads | Envelope in pick/carry/retreat scenes and validate |
| joint_operation/endpoints.py | build_local_query | Native local checker envelope dimensions and inverse G |
| joint_operation/aperture_geometry.py | region | Project tool and envelope into opening region |
| joint_operation/aperture.py | _already_inside | Opening-side classification using envelope |
| joint_operation/execution.py | attachment_confirmed | Actual attachment versus predicted geometry binding |
| placement_prior/ranking.py | rank_payload_clearance | Conservative clearance hints before retention |
| deploy/typed_driver_adapter.py | compute_placement | Optional conservative size sent to ComputePlacementV2 |
| attachment/attachment_placement_adapter.py | nominal_placement_response | Convert solver envelope centres to nominal targets |
| attachment/payload_envelope_geometry.py | geometry_at_box_pose | Envelope pose at nominal target |
| attachment/vacuum_backend.py | attach | Put conservative body in MoveIt attachment scene |
| routing/corridor_height.py | required_corridor_height | Conservative carrying height |
| routing/producer.py | edge_scene_states | Conservative carried/released scene body |
| atlas/graph.py | _payload_identity; _scenes | Payload cache identity and conservative scenes |
| deploy/hardware_place_planning.py | attachment_from_response | Decode and validate geometry for hardware planning |

C++ `grasp_local_check_node.cpp:Checker` consumes the already-conservative box_wdh and G from build_local_query; it does not apply another inflation. Scene-connection and certification consumers consume geometry indirectly through serialized phase PlanningScenes.

## Nominal consumers and gaps

- `joint_operation/prepare_node.py:_placements`: initial placement_query/admit_placement_targets uses detection width/depth/height. Its ranking geometry is only a proposal before actual grasp selection.
- `placement_prior/requests.py:enumerate_placements`: nominal enumeration and hard admission; envelope only in rank_payload_clearance/retention hints.
- `placement_prior/requests.py:admit_placement_targets`: nominal_dimensions_wdh supplied by callers.
- `placement_prior/task_slots.py:observed_placement_slots`: nominal query for floor/stack; proposed-envelope ranking afterwards.
- `joint_operation/runtime_ports.py:settled_admission`: geometry.measured_dimensions_wdh used for target admission. Needs separation of physical support and conservative obstacle-clearance checks, not blind replacement of all nominal data.
- `joint_operation/preparation_refresh.py:finalize`: refresh uses measured dimensions; geometry/motion certification still needs shared conservative checks.
- `deploy/typed_driver_adapter.py:compute_placement`: conservative path exists only if conservative_geometry supplied; otherwise falls back to caller box_wdh. Do not claim universally aligned.

Nominal use is intentional for suction footprint, measured contact evidence, physical support surface, release observation matching and nominal top/adjacency. Enlarging these would create fictitious supporting area or corrupt observation comparison. Alignment means the same frozen envelope for hard obstacle-clearance/motion checks and a bound nominal model for physical semantics.

## Existing packing structure

`src/luggage_packing/luggage_packing/placement_structural_payload.py:StructuralPayload.from_attachment` derives conservative_size_wdh, measured_dimensions_wdh, nominal_center_offset and attachment_digest from AttachmentGeometry. Its contract explicitly separates envelope gates/windows from nominal top adjacency. `placement_structural_candidates.py` validates box_size against payload.envelope. Current rg search finds from_attachment invoked in tests, not current joint_operation production enumeration; existence is not proof of runtime adoption. Flat/identity-rotation assumptions must be reviewed before reuse for measured tilted/eccentric contacts.

## Verification

Source call-site search across planning, packing and Gazebo Python modules; inspected exact constructor, transport, current prepare path, segmented compute adapter, local endpoint and phase-scene builders. No simulation/test run: read-only audit of call and geometry semantics, not behavior change. No new uncertainty values selected.

## Pointers

- `src/luggage_planning/luggage_planning/planning_contract/attachment_geometry.py`
- `src/luggage_planning/luggage_planning/planning_contract/payload_envelope.py`
- `src/luggage_msgs/msg/AttachmentGeometryV2.msg`
- `src/luggage_packing/luggage_packing/placement_structural_payload.py`
- `src/luggage_planning/luggage_planning/joint_operation/prepare_node.py`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py`
