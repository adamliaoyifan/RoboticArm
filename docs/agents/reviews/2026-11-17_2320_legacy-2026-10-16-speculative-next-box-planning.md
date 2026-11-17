# 2026-10-16 -- Next-box speculative planning and grasp selection

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User proposes planning the next box after the previous placement, using a standard
box first and refining against the measured next box. Treat this as speculative
candidate generation, not an executable trajectory or a measured production
placement input. Current real_scenario.md prohibits catalog geometry replacing
measured geometry in online placement/collision APIs. Any template experiment
must remain an explicitly hypothetical offline/cache branch until measured.

Proposed sequence: verify the previous placement and refresh measured occupancy;
precompute candidate slots, entry poses and transport route hints; measure the
next box before pick; jointly choose placement, grasp offset and viable IK branch,
checking full rigid tool/sensors and payload; pick with the selected offset;
confirm actual attachment and robot state; adapt candidates and certify the full
route against the updated scene before executing placement. Changed dimensions,
attachment or occupancy may require another candidate or full replan, not merely
small pose corrections. Fixed transit paths may only be reused after validation.

This could overlap computation with robot return/perception and reject invalid
targets earlier. No speedup is established. Evaluate exposed waiting time, cache
reuse/fallback rate, total task completion and contact/endpoint gates. Keep first
feasible execution planning separate from collection of diverse training paths.
The observed rigid sensor/container endpoint collision makes selecting grasp
offset BEFORE pickup essential; after center pickup, an arbitrary planned TCP
shift also changes box placement unless a physical regrasp occurs.

Discussion only; no product code, execution or new experiment. Existing G1
acceptance remains unchanged.

## Pointers

- docs/architecture/real_scenario.md
- docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_endpoint/README.md
- docs/plans/bounded_cartesian_corridor_experiment.md

## Module scope clarification

A background worker can overlap candidate computation with return/pick motion;
physical pick/place and final authorization remain ordered. Preserve nominal
orchestration states; PLAN_PLACE becomes cache adoption plus actual-state/scene
validation, with existing full planning fallback. The ROS-free reducer must not
own threads or ROS calls. Its node/effect adapter schedules background work.
The repository's luggage_bringup/scripts/orchestrator_node.py is ROS1 legacy,
not evidence of the active Humble owner; identify the actual runtime caller
before implementation.

Minimum integration surfaces: (1) new focused speculative candidate worker and
bounded cache, (2) orchestration effect adapter for submit/cancel/adopt, (3)
placement_solver/route_producer and place_service for reusable candidates and
warm starts, (4) pickup candidate selection linked to intended grasp offset,
(5) attachment_provider/place_tcp integration and final route validation.
SelectPlacePathV2 already carries dimensions, grasp, start joints, map revision,
geometry hash and attachment generation; place_tcp already transforms grasp
offsets. Reuse these contracts rather than assuming central grasp is hardcoded
everywhere or adding a duplicate grasp representation. Hypothetical candidates
must not be passed as an actual measured attachment claim.

Cache matches measured geometry, selected grasp, map/model identity and relevant
start-state assumptions; actual state mismatch requires reconnect/replan and
certification. Never overwrite the live MoveIt scene to serve a speculative
request. Bound/cancel speculative work and prioritize current execution planning.
No code or executable interface plan produced; scope remains discussion.

## Grasp-offset frame chain

Notation: ^A T_B maps coordinates from B to A. W=world, C=container_link,
B=the consistently directed box-centre frame, T=suction_contact_frame,
S_i=each rigid end-effector collision link/frame including its collision origin.
Candidate grasp G=^B T_T. Current grasp transport names source=T,target=box;
this is ^B T_T, not its inverse. Existing frame_transforms.box_to_tool_target
implements ^F T_T=^F T_B G. Choose the box_axis_pi representative consistently
between pickup and placement; do not silently flip axes by pi after selecting G.

Inputs: immutable verified occupancy plus container hull/world transform;
calibrated rigid TCP-to-tool collision geometry; proposed box-centre placement
poses including orientation; measured box dimensions and pickup pose; measured
sealable suction candidates and allowed grasp orientation/load constraints;
current joints/model for subsequent IK and route feasibility. Before measured
pickup, template results remain speculative, with explicit size/grasp domains.
Occupancy alone cannot determine a unique usable grasp offset.

For each measured suction candidate, derive G=(^W T_B_pick)^-1 ^W T_T_pick.
Alternatively propose G within a measured sealable patch and regenerate a valid
candidate, never blindly shift an already validated candidate's pose. Evaluate
^W T_T_place=^W T_C ^C T_B_place G and
^W T_S_i=^W T_T_place ^T T_S_i against private frozen world geometry. This rigid
assembly test needs no arm IK. Include payload, container and occupied/unknown
space policy, existing margins, and modeled allowed contacts. Follow with arm IK,
local insertion/descent and retreat plus transport/full-route certification.
The diagnosed failure is a TRAVERSE endpoint, not necessarily the final resting
box pose: screen critical stage endpoints and sweeps, not only final place.

Start with a bounded set of supported grasp candidates, ranked by minimum path
clearance, offset/load quality and joint feasibility; fail or change placement
if none qualify. Collision penetration is not a grasp-offset prescription.
For fixed orientation, delta_p_T_world=R_WB_place delta_g_B. If suggesting a world
shift, delta_g_B=R_WB_place^T delta_p_T_world, then delta_p_pick_world=
R_WB_pick delta_g_B. Thus equal numeric world shifts at pick/place are generally
wrong. Actual pick contact is ^W T_B_pick G; candidate-driven waypoint builder
already derives approach/attach/retreat from the contact and normal rather than
box centre. Return candidate ID, G, slot, observation/snapshot/calibration identity
as one selection. After attach, attachment_provider records actual G; place_tcp
recomputes with it and route is revalidated. Robot-attached payload uses G^-1.
No code or online experiment performed for this design clarification.

## Historical provenance

Imported from `docs/agents/reviews/2026-10-16_speculative-next-box-planning.md`; original SHA-256 `ebb34731097357e49195001c16165a55e1ab5c48046912286d05c97fd99107fe`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
