# QP carry trajectory planner (SQP + OSQP, piecewise-jerk)

- status: diagnostic snapshot only; not a production chain and not a freeze candidate
- worktree: `/tmp/elfin-st09-g3`
- branch: `implementation/frame-migration-st09-g3`
- base: `2ea75165dd05de4ce042084e300a6b2f725447e3` (dirty; see the handoff manifest)
- owner: eng/claude, model glm-5.3
- source discussion: cursor/grok-4.7, 2026-10-02
- solver choice: OSQP 1.1.3, pinned
- scope: offline module, rehearsal-52 replay, selector/probe/executor wiring, one domain-7 non-scored rehearsal

## Boundary

The module sits in the shared dirty tree with zero commits above `2ea7516`.
Checkpoint `ST09-g5-dirty-checkpoint-20261002` is the recovery snapshot.
It is not a freeze candidate.

Diagnostic findings, the fail-closed certifier, and the rehearsal-52 / replay
samples can be reused. Production place motion converges to MoveIt 2 plus
the reachable directed graph. A higher ST09 generation does that convergence.
Green `qp_carry` unit tests do not add a long-term parallel carry planner.

## Why

In rehearsal 52, box 1 was rejected with `PLACE_PROBE_FRACTION_REJECT`
(fraction 0.13120567375886524 < 0.95). `_frame_probe_winner` in
`src/luggage_gazebo/scripts/motion_occ_eval_driver.py` treats the carry
polyline as a strict straight-line `GetCartesianPath` request. Start and goal
IK both existed (`ik_ok` true, `ik_reject` 0, 5 geometric rows, 3 waypoints).
Only the straight-line interpolation between them failed. The polyline is a
reference. The motion is a smooth joint trajectory around that reference.

Reuse what already exists:

- A timed `joint_path` segment. `motion_frame_contracts.py` admits it, and
  `MotionExecutor._execute_timed_joint_v2` submits it without retiming.
- `SelectPlacePathV2.srv` already returns `motion_segments`, so no message
  change is required.
- Python FK: `offline_ik.Urdf.tcp`. IK refinement: `offline_ik.refine_to_pose`.
- Gates: `wrist_margin` (`|q5 - k*pi| >= 0.50`, no branch crossing), j6
  rotation `<= 2.5` rad, `cartesian_excursion`, tool-down tolerance 0.05 rad.
- `OccupancySnapshot` / `sweep_polyline` in `occupancy_place_paths.py`.
- Hardware limits in `trajectory_timing.py`: 60 deg/s and 20 deg/s^2 for both
  acceleration and deceleration.

## Pipeline

```text
selector row (polyline, slot, payload)
  -> resample + chained IK = q_ref
  -> goal IK on the start wrist branch
  -> free-space corridor per knot
  -> SQP: linearize, OSQP, trust region
       limit-violation -> stretch horizon T and repeat
  -> nonlinear certifier, dense sampling
       pass -> timed joint_path MotionSegmentV2
       fail -> row reason, next row
  -> executor: admit, start-state check, sweep, execute
```

## Algorithm

### 1. Decision variables

Uniform grid `t_k = k * dt`, `dt = T / N`. Default `dt` is 0.1 s. Clamp `N`
to [30, 200]. Each knot carries `z_k = (q_k, qdot_k, qddot_k)` in R^18.
Jerk is constant on each interval. Continuity is linear:

```text
qdot_{k+1} = qdot_k + (dt/2) * (qddot_k + qddot_{k+1})
q_{k+1}    = q_k + dt*qdot_k + (dt^2/3)*qddot_k + (dt^2/6)*qddot_{k+1}
```

Acceleration is continuous (C2). Velocity and acceleration are bounded at the
knots. Jerk on an interval is `(qddot_{k+1} - qddot_k) / dt`.

### 2. Cost at SQP iterate q_bar

```text
J = w_j * sum ||(qddot_{k+1} - qddot_k) / dt||^2
  + w_a * sum ||qddot_k||^2
  + w_r * sum ||q_k - q_ref_k||^2_Wr
  + w_c * sum ||p_c(q_bar_k) + J_c(q_bar_k)*(q_k - q_bar_k) - c_k||^2
  - w_s * sum grad(log mu(q_bar_k))^T * (q_k - q_bar_k)
  + rho * sum ||q_k - q_bar_k||^2
  + w_sigma * sum s
```

- Jerk and acceleration make the motion smooth. Speeding up and slowing down
  are allowed. Only the rates are bounded.
- `Wr` weights the middle of the path lightly. The polyline is a guide.
- The obstacle term pulls payload control points `p_c` toward the corridor
  center `c_k`.
- The singularity term rewards higher manipulability
  `mu = sqrt(det(J J^T))`, linearized as a gradient.
- `rho` is the trust-region proximal term. `s >= 0` are elastic slacks, so
  the QP always returns a measured violation instead of failing closed inside
  the solver.

### 3. Constraints, all linear in z

- Boundary, rest to rest. Start: `q_0 = q_start`, `qdot_0 = qddot_0 = 0`.
  End: `q_N = q_goal`, `qdot_N = qddot_N = 0`.
- URDF joint limits.
- `|qdot| <= 60 deg/s`. `|qddot| <= 20 deg/s^2`. Acceleration and
  deceleration use the same limit.
- `|jerk| <= j_max`. Default 60 deg/s^3. Record the value in the manifest.
- j6 stays within 2.5 rad of its start value.
- Wrist, exact and convex: `q5` stays in `[k*pi + m, (k+1)*pi - m]`, where
  `k` is the start wrist branch and `m = 0.50`. If goal IK has no solution
  on that branch, reject `QP_WRIST_BRANCH_CHANGE`. Elbow and shoulder
  singular bands are added only after a numeric scan (where `sigma_min(J)`
  goes to zero) and a confirming test.
- Minimum dexterity, linearized, only when `sigma_min(q_bar_k) < 2*sigma_floor`:
  `sigma_min(q_bar_k) + grad(sigma_min)^T (q_k - q_bar_k) >= sigma_floor - s`.
- Corridor, linearized FK: `l_k <= p_c(q_bar_k) + J_c (q_k - q_bar_k) <= u_k + s`
  on the 8 payload corners (grasp offset and yaw from the slot), the TCP, and
  the wrist center (`elfin_link5` origin) padded by the arm radius.
- Tool down. Rotation error `e = log(R_ref^T R(q))`, linearized with the
  angular Jacobian. `|e_x|, |e_y| <= 0.05`. `|e_z - psi_ref| <= psi_tol`
  (default 0.10 rad) so the swept payload footprint stays valid.
- Trust region: `|q_k - q_bar_k| <= Delta`.

### 4. Free-space corridors

Container frame, from the 2.5D height map. For each knot, start from the
current payload-bottom position, or the reference position if the current one
is in collision.

- Grow an axis-aligned xy rectangle cell by cell in four directions. Stop at
  hull walls minus the wall margin, at a 0.30 m per-side cap, or when a
  column top would exceed `z_bottom - clearance`.
- `z >= max(column_top) + clearance` over that rectangle.
  `z <=` ceiling minus arm overhead (`suction_ceiling_z`).
- A knot whose payload straddles the opening plane is bounded by the opening
  aperture, shrunk by the payload half-extents. A knot fully outside the
  container is bounded by the scene limits only.
- Rebuild corridors every SQP iteration around the current iterate. Keep knot
  spacing below one cell. The certifier checks the gaps between knots.

### 5. Reference and goal

- Resample the selector polyline by arc length into `N+1` poses. Hold
  tool-down. Slerp yaw to the slot yaw.
- Chained `refine_to_pose`. Seed each pose with the previous solution and
  `wrap_near`. A failed intermediate IK keeps the last solution and is
  flagged. The QP is expected to repair it.
- Goal IK is hard. Choose the solution on the start wrist branch with the
  smallest maximum joint step. If none exists, return `QP_GOAL_IK_FAIL`.
- Starting horizon `T0` is 1.1 times the per-joint trapezoid minimum time
  over `q_ref`, using the hardware limits.

### 6. SQP loop

Trust-region sequential convex programming. The sparsity pattern is fixed
per `N`. Each iteration calls `osqp.update(...)` and warm-starts.

1. Linearize FK and the analytic geometric Jacobian
   (`z_i cross (p - o_i)`) at every knot.
2. Solve the QP.
3. Evaluate the true nonlinear merit: cost plus `mu_pen` times the sum of
   nonlinear violations.
4. Accept the step when the actual-to-predicted improvement ratio is above
   0.25, then grow `Delta` by 1.5. Otherwise halve `Delta`.

Stop when improvement falls below `tol`, `Delta < Delta_min`, or 15
iterations. If the violation is still above `tol`, multiply `mu_pen` by 10,
at most 3 times. If the remaining violation is from velocity, acceleration,
or jerk (nonzero duals), set `T <- 1.25 T` and retry, up to 3 times.
Otherwise return `QP_INFEASIBLE_CORRIDOR`, `QP_NOT_CONVERGED`, or
`QP_SOLVER_FAIL`.

OSQP settings are fixed (polish on, fixed `max_iter`, `eps_abs`). Identical
inputs must produce an identical output hash. Import `osqp` lazily. If it is
missing, return `QP_SOLVER_UNAVAILABLE`.

### 7. Certifier

Independent and fail-closed. Sample the piecewise-jerk solution every 10 ms
and check with true FK:

- `sweep_polyline` with the payload footprint, plus hull and ceiling margins
- tool-down tilt `<= 0.05` rad
- `wrist_margin` ok, and j6 rotation `<= 2.5` rad
- `cartesian_excursion` ok
- velocity, acceleration, and jerk limits
- final pose error `<= 2` mm and `<= 0.01` rad

In live mode, also call MoveIt `/check_state_validity` at a fixed stride
(full arm, attached box, self-collision, container mesh).

Reason codes: `QP_CERT_COLLISION`, `QP_CERT_TOOL_TILT`,
`QP_CERT_SINGULARITY`, `QP_CERT_LIMITS`, `QP_CERT_GOAL_ERROR`.

## Code layout

ROS-free core under `src/luggage_planning/luggage_planning/qp_carry/`:

- `kinematics.py`: frames, analytic Jacobian, control points, `mu`,
  `sigma_min`, and gradients. Built on `offline_ik.Urdf`.
- `corridor.py`: per-knot boxes and aperture constraints.
- `reference.py`: resampling, chained IK, goal branch, `T0`.
- `piecewise_jerk_qp.py`: sparse `P, q, A, l, u` and the OSQP wrapper.
- `sqp.py`: trust region, merit, penalty schedule, horizon stretch.
- `certifier.py`: dense nonlinear verification.
- `planner.py`: `plan_carry_trajectory(request) -> QpCarryResult`.
- `src/luggage_planning/config/qp_carry.yaml`: weights, limits, `dt`,
  corridor margins, solver settings.
- Dependency: `osqp==1.1.3`, noted in `package.xml`.

## Wiring

- `trajectory_selector.py` `_carry_segments`, when `carry_planner: qp`:
  plan candidate rows in score order. The first certified row becomes a
  timed `joint_path` (`path_source=qp`) with positions, velocities,
  accelerations, and `time_from_start`. Every rejected row keeps its QP
  reason in `rows_json`. A planning failure is not `BIN_FULL`. The final
  vertical place descent stays the existing short Cartesian segment.
- `motion_occ_eval_driver.py` `_frame_probe_winner`: when
  `path_source == qp`, the probe is the selector certificate plus
  `probe_segment_v2` admission. Skip the Cartesian fraction gate for that
  segment only. Other sources keep the current gate.
- `motion_executor.py` `_execute_timed_joint_v2`: reject
  `QP_START_STATE_MISMATCH` when `max |q_current - q_0| > 0.01` rad.
  Re-run the occupancy sweep on the timed knots when occupancy is present.
- T0 manifest: `qp_carry_config_hash`, the `osqp` version, and
  `carry_planner`.

## Evidence

Planning boundary: carry trajectory.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| carry trajectory | reason, iterations, solve ms, T, N, max violation, min clearance, min sigma_min, min wrist margin, peak abs qdot/qddot/jerk, input hash | any QP or certifier reject | `qp_input.npz`: start joints, q_ref, corridors, last linearization, config, surface hash. T3 duals only on request | the rejected row | 2 MB/row, 20 MB/run | `scripts/replay_qp_carry.py --input qp_input.npz` |

## Acceptance

1. Unit tests, ROS-free, `colcon test --packages-select luggage_planning`:
   - Free-space rest-to-rest: boundary velocity and acceleration `<= 1e-6`;
     every dense sample inside the velocity, acceleration, and jerk limits;
     start and goal exact.
   - One acceleration phase and one deceleration phase.
   - A reference through `q5 = 0.2` keeps margin `>= 0.50` and never crosses
     a wrist branch.
   - A goal on the other wrist branch returns `QP_WRIST_BRANCH_CHANGE`.
   - A column blocking the straight line: zero sweep hits, clearance at or
     above the configured value.
   - Tilt `<= 0.05` rad everywhere.
   - A goal inside an occupied column returns `QP_INFEASIBLE_CORRIDOR`.
   - Identical inputs produce an identical output hash.
2. Offline replay of rehearsal-52 box 1 (revision-2 surface, 5 candidate
   rows, start joints from `replay/joint_ring.jsonl` at the probe stamp):
   at least 1 certified row, and box 0's executed row also certifies.
   Report median and max solve time. Budget: max `<= 3` s per row.
   Write JSON plus a PNG overlay by extending
   `scripts/render_probe_fraction_reject.py`. Zero certified rows is a
   finding with per-row reasons, not a pass.
3. Live non-scored rehearsal: domain 7, `gui:=false`, `use_rviz:=false`,
   3 boxes, `carry_planner:=qp`, clean-room checks before and after.
   Box 1 and box 2 selected with `path_source=qp`, `ExecuteTrajectory`
   SUCCESS, planned-versus-actual joint error `<= 0.05` rad. Existing
   place-error and drift gates stay unchanged and must pass. Run
   `scripts/stop_sim.sh` and confirm zero residual processes.

## Handoff

The user directed this plan to eng/claude, model glm-5.3, on 2026-10-02.
Implement it in `/tmp/elfin-st09-g3`. Do not rewrite claimed ST09 generation
5 (`Q-20261001-1`, owner cursor/grok-4.7, plan revision `ca8426f`). This
file is the algorithm. The question thread is the handoff. Eng does not
open a runnable subtask; reviews owns that dispatch if a generation is
required later.

Experiment package:
`/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-qp-handoff-20261002/`.
