# Geometric collision and contact policy

The penetration tolerance for eligible contacts is **0.001 m inclusive**. Its single
source is `luggage_description/config/collision_penetration_tolerance_m.txt`.
Python loads the installed resource; CMake generates the native constant from
that same installed resource. A change requires rebuilding description and
planning and restarting consumers; mixed old/new installations are unsupported.
This is an engineering geometry tolerance, not a claim of millimetre sensor
accuracy or authorization to push into physical objects.

For simulation and S20 hardware, every backend-reported contact between two
robot links fails collision checking, including contact at **zero depth**.
Only approved `ALWAYS` pairs in the SRDF/ACM are exempt. A conditional
predicate cannot waive robot self-contact. This applies to all 34 checked
S20 link pairs, including the ten outside the tool versus moving arm set.

For link–world, attached–world, attached–link and attached–attached pairs,
in either order, finite depth in [0, 0.001 m] is numerical contact. Deeper,
negative, nonfinite or incomplete evidence cannot establish clearance.
Scoped touch links and pickup departure rules remain separate. Before
exempting a declared support pair, the route validator requires a distinct
attached payload and world object in that leg's scene. Neither ID may name
a robot link.

Joint limits, FK residual, tool attitude, sampling resolution, unknown-space
policy, safety envelope and control-force limits are different quantities and
must not be changed by replacing arbitrary epsilon literals.

## Check inventory

### Tool versus moving arm (P0-A)

The four modeled tool bodies (`suction_panel`, `eef_mount_adapter`,
`camera_link`, `mid360_mount_frame`) must be checked against `elfin_base`
and `elfin_link1..5`: all 24 pairs. Link5 is across moving joint6 and cannot
be exempted on the basis of flange proximity or a collision-free sample set.
The canonical lists live in `joint_operation/tool_arm_acm_policy.py`; CMake
generates the native lists from that source. Every scene-load boundary refuses
`ALWAYS` with `TOOL_ARM_ACM_EXEMPTION_FORBIDDEN`, including default entries
without explicit required-pair overrides. These pairs must also remain
free of conditional allowances.

In observed C++ simulation the policy's `tool_arm_planning_margin_m`
defaults to 0.002 m and may only increase. Apply it to endpoint IK, phase
scenes, connections and timed samples. Include it in clearance proof cache
identity. A proof miss requires exact checks. The independent validation
threshold remains 0 m. A planning distance lower bound and an exhaustive
audit minimum are distinct quantities.

The horizontal and vertical additions `collision_margin_m` and
`vertical_collision_margin_m` are nonnegative and default to zero. They
configure the private snapshot and placement admission. The nominal footprint,
existing payload padding and 1 mm numerical contact tolerance remain separate.
Changing a release height changes the tested pose and grants no contact exemption.

Online planning, certification and postprocessing never silently repair a
submitted ACM. The explicit offline `derive_corrected_scene_acm` helper returns
an independent copy; its caller must renew content hashes/identity and retain
original-to-derived provenance. Old certificates cannot authorize that copy.

The 14 fixed-assembly pairs (tools internally and tools versus link6/end_link)
require a recorded fixed-joint topology and CAD/FCL assembly audit. Re-audit
after CAD or extrinsics changes. Fixed transforms alone do not justify an
incorrect geometric overlap. All tool versus environment/non-target cargo
checks remain enabled. Target-contact touch links are exactly `suction_panel`
and `suction_contact_frame`, scoped to existing contact phases and footprint
checks; arm links and sensor bodies must not be exempted against the payload.
Splitting the panel's p04 contact face into a separate link is deferred to P0-B.
Historical deployment/calibration SRDF SHA receipts are not rewritten by this
repair; they require explicit requalification after the SRDF change.

### Collision consumers

| Gate | Rule and owner |
|---|---|
| Known cargo/occupied OBB overlap | normalized SAT with shared tolerance; no geometry resize |
| Nominal placed AABB / footprint overlap | shared tolerance; existing requested spacing remains |
| Legacy observed occupancy overlap default | shared tolerance instead of one map cell |
| Necessary target prefilter | inset proof remains; reject only overlap above shared tolerance |
| Rigid tool prefilter | shared native contact predicate |
| Local PICK/PLACE paths and snapshot IK | shared native contact predicate; support ownership checks retained |
| V2/V3 EIT*/RRTConnect/etc connection | shared native contact predicate for endpoints, search and output |
| Legacy MoveIt connection pipeline | same predicates installed on its private ACM |
| shortcut/TOTG native worker | shared native contact predicate |
| Full six-leg / single-path validator | same predicate; signed clearance measured separately |
| Python certificate consumer | accepts signed clearance >= -tolerance; still requires native all-valid, identity, complete samples and scoped support |
| Drake proposal | collision lower bound = requested extra clearance - tolerance |
| TrajOpt proposal | hard collision margin = -tolerance; positive soft avoidance cost unchanged |

The native helper installs conditional predicates only for eligible shallow
pairs and reruns the check so the backend can discover other contacts,
including deeper contacts on the same pair. Empty evidence or a retry
that makes no progress fails closed.
The private scene installer clears stale conditional link–link allowances
and preserves approved assembly exemptions.

## Deliberately distinct rules

- Unknown/inactive cells and outside-observation coverage are not sensor-free;
  their conservative admission and evidence provenance are unchanged.
- Cargo projection attribution and negative-space enclosure proofs retain strict
  intersection. Applying collision tolerance there could falsely authorize
  clearing geometry or leave projected cells unexplained.
- Closed-hull containment and opening passage constraints remain explicit
  geometric-domain constraints, not permission to leave the declared container.
  They may be stricter than the collision checker at its boundary.
- Support ratio/height, designated pickup departure support, allowed normals,
  and release ownership remain independent. No new support contact is invented.
- Layout gaps, voxel quantization and map resolution are not contact tolerance.
- Optimizer proposal models are not full execution authority: original native
  whole-chain certification and live execution barriers remain required.

No claim is made that every gate has the same scalar threshold: their meaning
is standardized, while only physical-geometry intersection checks share the
penetration threshold. Historical offline-only tools retain their frozen
semantics unless explicitly migrated; archives are never rewritten.

## Bodies this tolerance does not resize

The 1 mm tolerance is a contact predicate. It does not choose which body is
tested.

- Planning carry and release use the safety envelope: measured size plus
  `planar_padding_m` 0.01 m on each local X/Y face. Height is not padded.
- Occupied map cells keep their measured voxel size. Production
  `collision_margin_m` and `vertical_collision_margin_m` are 0.
- Simulation suitcase collision is `meshes/suitcase_shell.stl`, the visual
  mesh with soft straps removed. Planning does not substitute that mesh for
  the safety envelope.

## Contact-aware motion is separate

Lower normal velocity reduces incident kinetic energy, approximately
E=0.5*m_effective*v_normal^2, but position error against stiffness can sustain
force even at zero velocity. A simple compliant model has force approximately
k*penetration + c*penetration_rate; peak force also depends on damping,
controller reaction, posture-dependent effective mass, friction and grasp.
An actual allowed-contact mode needs scoped object/face/phase rules, velocity
and force bounds, contact feedback, compliant control and bounded stop/recovery.
The current 1mm change does not add that mode.

References:
- [MoveIt Humble conditional ACM](https://moveit.picknik.ai/humble/api/html/namespacecollision__detection_1_1AllowedCollision.html): pair/contact predicates; callbacks must be reconstructed locally, not assumed serialized in PlanningScene.
- [Drake compliant contact](https://drake.mit.edu/doxygen_cxx/group__compliant__contact.html): stiffness/dissipation and penetration model, not collision-free planning permission.
- [FZI Cartesian compliance controller](https://github.com/fzi-forschungszentrum-informatik/cartesian_controllers/blob/ros2/cartesian_compliance_controller/README.md): combined motion/force tracking; requires compatible robot interfaces and feedback.
- [UR force-mode controller](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/usage/force_torque_control.rst): manufacturer force mode, not automatically transferable to Elfin ServoJ.

These are established patterns, not evidence that all projects use a universal
1mm tolerance or that this robot is already qualified for force-limited contact.
