# 2026-09-22 -- Elfin singularity detection and avoidance

- status: done
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: question
- parent: n/a
- subtask: n/a
- depends_on: none
- revision: 0dec673299c04527fbb523abdc70048a9c9620df

## Post -- eng/cursor -- 2026-09-22 09:58 -- cursor/grok-4.6

User-directed research: which ready methods locate or prevent Elfin S20 singularities, and at which packing poses this arm actually enters them. Closed-form wrist/elbow/shoulder versus one numerical Jacobian net. Do not bind elbow/shoulder refuse gates without a measured false-reject split from packing tracks.

## Pointers

- `docs/status/evidence/singularity_research/2026-09-22_kdl_scan/RESULT.md`
- `docs/status/evidence/singularity_research/2026-09-22_kdl_scan/summary.json`
- `src/luggage_planning/test/data/wrist_singularity_segments.json`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `src/luggage_planning/scripts/ros1_reference/motion_planner_node.py` (`_planned_manipulability`)
- `src/luggage_planning/scripts/reachability_atlas_builder.py` (manipulability array is allocated, never filled)

## Open

- none

## Reply -- eng/cursor -- 2026-09-22 09:58 -- cursor/grok-4.6

There is no Elfin-specific drop-in that places or fences singularities. The usable methods are the textbook 6R split plus a Jacobian SVD on the same URDF, and the industrial habit of keeping Cartesian legs off the bad set.

Ready methods, ranked for this stack:

1. Closed-form on this kinematics (Siciliano decoupling still works with an offset wrist). Wrist `min |j5 − kπ|` plus branch cell is already in `wrist_margin`, threshold 0.50 from 45 recorded tracks. Elbow `|sin j3|` is the stretched-arm factor; on this URDF `j3 = 0` is that pose. Shoulder is XY of the J5 origin to the J1 axis, but the working cylinder is `r ≈ 0.18 m` (J2 offset 0.2295 m), not `r = 0`.
2. One numerical net: geometric J from the URDF, then `min σ(J)` or Yoshikawa `∏σ = √det(JJᵀ)`, SVD-U for the lost Cartesian twist. Does not need `/compute_fk`. This machine has PyKDL but not Pinocchio or `moveit_py`. A hand-built KDL chain disagreed with URDF FK by 1.16 m; the geometric J matches finite difference at 5e-8. When a MoveIt model is loaded, `RobotState.get_jacobian` is the right production source. Humble `kinematics_metrics` exposes Yoshikawa and `σ_min/σ_max`; MoveIt Servo uses condition-number slowdown (`lower_singularity_threshold`). ROS1 already computed endpoint `prod(svd)` and never gated on it.
3. Prevention, not detection: joint-space / PTP for long hops (transit is already OMPL), lock the IK branch (`equivalent_tool_down_pose`), keep tool-down packing at `j5 ≈ π/2`, keep the work cell in front of the base (UR inner-cylinder rule). ABB SingArea / UR keep-out cylinder / servo condition number are the vendor versions of the same idea. TrajOpt manipulability costs and OMPL custom constraints exist but are not in this launch.
4. Pose maps: the reachability atlas has a `manipulability` grid that is written as zeros. Interior-view scoring already has a manipulability term. Filling the atlas would score slots, not the carry path. Packing slot poses themselves are well-conditioned (shoulder r ~ 1.24–1.40 m, j5 at π/2). The failures are path-level.

Where this arm actually goes singular on measured packing motion:

- Packing cartesian (stage, traverse, insert, descend, retreat): 245 waypoints, `σ_min ≥ 0.205`, j5 margin ≥ 1.547, `|sin j3| ≥ 0.75`, r ≥ 0.241. No numerical hit.
- Transit / place_exit: 84 waypoints with `σ_min < 0.05`. Closed-form at (j5 < 0.50, `|sin j3|` < 0.20, r < 0.22) explains 75 of 84 and misses 9, including two place_exit samples with j5 at π/2 and `σ_min` 0.001 / 0.041.
- SRDF `home` and `up` are at `j5 = 0` and `j3 = 0` (`σ_min = 0`). Production `pickup_observe` is not.

Recommendation, unchanged by the extra closed-form knobs: keep the wrist refuse gate. Do not OR elbow or shoulder into the refuse path until a larger packing corpus splits false rejects (a shoulder r < 0.25 gate already clips `stage_late`). If a second net is added, log `min σ` on every planned joint track first; on this fixture `σ_min < 0.05` has zero packing hits and catches the nine closed-form misses. Jacobian mixed units (m vs rad) mean that 0.05 is frame- and scale-specific to `elfin_end_link`.

## Reply -- eng/cursor -- 2026-09-22 10:04 -- cursor/grok-4.6

Industry practice: 6R arms do not remove singularities. Plants keep Cartesian (LIN/MoveL) out of them, use joint-space (PTP/MoveJ) for transit, lock the IK branch, and if a Cartesian controller must run near one, regularize J^+ (damped least squares / SVD) or slow by condition number (MoveIt Servo, UR protective stop). Vendors expose keep-out cylinders (UR inner workspace), SingArea, and wrist-align warnings. 7DOF and offset wrists reduce, they do not delete, the same three families. Detection gates are a last backstop, not the primary fix.
