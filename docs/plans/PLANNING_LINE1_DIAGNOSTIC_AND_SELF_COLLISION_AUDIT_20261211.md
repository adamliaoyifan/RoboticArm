# Line 1 Lightweight Read-Only Diagnostic & P0 EEF Self-Collision Audit Plan

- **Date**: 2026-12-11
- **Status**: `dispatch_ready` (direct handoff to `codex / gpt-6-astra` Astra high; no `agent_notify` / `OPEN.md` mailbox row)
- **Worktree**: `/tmp/elfin-planning-demand-v2` (branch `perf/planning-demand-digests-20261210`)
- **Base revision**: `44493b1e0d4463c3e653574fb44c53f15edbf919` (clean worktree; pinned B0 native source `2a072a35`)
- **Mode**: **Strictly read-only diagnostic & audit**. Zero edits to workspace product code, zero writes to `/home/adamliao/work/elfin_humble_ws/install/` or `/tmp/elfin-planning-demand-v2/install-plan-opt*`, zero production default changes, zero Gazebo/hardware runs, zero modification of archived campaign evidence.

## 1. Purpose & Decision Questions

Two cumulative 10-box offline campaigns ([PLANNING_TWO_CAMPAIGN_FAILURE_TIME_ANALYSIS_20261211.md](file:///home/adamliao/work/elfin_humble_ws/docs/status/PLANNING_TWO_CAMPAIGN_FAILURE_TIME_ANALYSIS_20261211.md)) and the 14-box trajectory shape study ([PLANNING_TRAJECTORY_SHAPE_RESEARCH_20261211.md](file:///home/adamliao/work/elfin_humble_ws/docs/status/PLANNING_TRAJECTORY_SHAPE_RESEARCH_20261211.md)) plus source review established three concrete facts that must be measured before changing product code:

1. **P0 Safety / Self-Collision Gap (Source-Established)**:
   - [`S20_with_camera.srdf:54-96`](file:///home/adamliao/work/elfin_humble_ws/src/luggage_description/config/S20_with_camera.srdf#L54-L96) and [`S30_with_camera.srdf:58-100`](file:///home/adamliao/work/elfin_humble_ws/src/luggage_description/config/S30_with_camera.srdf#L58-L100) blanket-disable collisions (`reason="Never"`) for all **20 movable pairs** `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame} × {elfin_link1, elfin_link2, elfin_link3, elfin_link4, elfin_link5}` (even though only `{elfin_link6, elfin_end_link, suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame}` form a fixed-joint rigid group).
   - MoveIt bakes these SRDF exemptions into every `PlanningScene.allowed_collision_matrix`, so all native planners and `ValidateRouteV2` inherit them — and archived `scene_cdr` snapshots also carry them inside `scene.allowed_collision_matrix`.
   - **Decision Question D0**: (a) Across actual URDF CAD meshes, which of those 20 pairs are physically clear across valid `J6`/arm poses vs have genuine CAD flange overlap (specifically checking `link5` separately from `link1..4`)? (b) Do any of the **14 already-adopted 6-leg trajectories** (`A1..A8`, `B1..B6`) actually self-collide between EEF links and `elfin_link1..5` when evaluated under the corrected ACM at `<= 10 ms`?
2. **Layer-2 Solvability & Height-Fallback Capability (Source-Established Mechanism, Unproven Solvability)**:
   - [`priority_placement.py:12-13,145`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/priority_placement.py#L12-L13) collapses all non-floor layers into boolean `upper` (index 0), ranks `depth_cell` at index 1, and puts `support_height_m` last (index 7). Together with [`position_batches.py:232-240`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/position_batches.py#L232-L240), back-wall Layer-3 tops (`0.584 m` in `A9`, `0.600 m` in `B7`) monopolized `NATIVE_CAP = 64` while 38 Layer-2 regions in `A9` (`depth 23..56`) and 37 Layer-2 regions in `B7` (`depth >= 20`) received `0` native attempts.
   - User product ruling (2026-12-11): when a higher layer cannot be placed, gracefully fall back to second priority — fill Layer 2 first before stacking Layer 3.
   - **Decision Question D1**: On frozen `A9` and `B7` inputs under the exact same `32 slots / 64 native / 32 branches / 1200 s` caps and pinned B0 native binaries, do untried Layer-2 regions produce valid `PLACE` local branches and complete 6-leg native `<= 10 ms` certified plans (`PLAN_READY`), and do those plans pass the D0 corrected EEF↔`elfin_link1..5` self-collision audit?
3. **`PLACE` Entry/Departure Failure Decomposition (Unproven Split)**:
   - On the 128 archived failed `PLACE` requests: 102 failed `place_entry` IK with `collision_checks = 0` across all 816 attempts; 26 passed `place_entry` and full carrying `place_contact` (`0` collisions, `0` jumps) and failed only during unloaded vertical `place_departure` (`release_tool + 0.25 m`, [`place_targets.py:16-22`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/place_targets.py#L16-L22), [`waypoint_generator.py:19-23`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/place/waypoint_generator.py#L19-L23)).
   - **Decision Question D2**: How many of the 102 `place_entry` failures are true kinematic workspace limits vs KDL 50 ms / 8-seed convergence failures vs grasp-offset distance (`-X` door-side offset)? And how many of the 26 `place_departure` failures are rescued by lower unloaded retreat height (`+0.15 m` / `+0.10 m`) while still connecting cleanly outside?
4. **Client Scene/Key Function-Level Split (Preparing Immediate Next Line 2 / Line 3 Delivery)**:
   - Source review identified [`frozen_scene.py:112-135`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/frozen_scene.py#L112-L135) (only `CollisionObject` cached; `octomap`/`ACM` fall through to `exact_value(_message(tree))`), [`scenes.py:258-288`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/scenes.py#L258-L288) (eager 3-phase `serialize+zlib`), and [`shared_search_ports.py:39-57`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/shared_search_ports.py#L39-L57) (`decode_scene + semantic_message + freeze(query)`).
   - **Decision Question D3**: What is the exact instrumented function-level split inside `work_key_compute` (`31.5 s`), `candidate_scenes` (`20.8 s`), and `candidate_intern` (`7.1 s`) on `A9`?

---

## 2. Frozen Environment, Inputs & Strict Boundaries

- **Interpreter & Environment**:
  - `source /tmp/elfin-planning-demand-v2/scripts/setup/env.sh` (ROS `/usr/bin/python3` 3.10 only; conda deactivated).
  - Source isolated overlay `/tmp/elfin-planning-demand-v2/install-plan-opt/setup.bash` over `/home/adamliao/work/elfin_humble_ws/install/setup.bash` ONLY for read-only replay drivers; keep `PYTHONNOUSERSITE=1` for plotting/analysis scripts.
  - CPU pinning: `taskset -c 10,11`; isolated `ROS_DOMAIN_ID` (e.g., `224`, verify zero lingering ROS/native processes before & after).
  - Native binaries: pinned unchanged **B0** binaries (`2a072a35`) + standalone diagnostic binaries built ONLY inside an isolated scratch build directory under the evidence tree (never writing to `install-plan-opt*` or primary `install/`).
- **Frozen Archived Inputs (Read-Only, Verify SHA-256 Before Use)**:
  - Campaign A (`A1..A8` + `A9`): `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_offline_ten_boxes/20261211/`
  - Campaign B (`B1..B6` + `B7`): `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_offline_four_tier_ten_boxes/20261211/`
  - Two-campaign analysis & 128 PLACE replay archive: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_two_campaign_analysis/20261211/`
  - 14-box trajectory shape archive: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_trajectory_shape/20261211/`
  - Ceiling contract: all archived inputs are historical `2.01 m` `inputs03` scenes; **never** substitute `2.117 m` deploy scenes or deploy TF.
- **Immutability & Cleanliness Rule**:
  - Zero edits to any file under `src/` in either `/home/adamliao/work/elfin_humble_ws` or `/tmp/elfin-planning-demand-v2`.
  - Zero writes to `/home/adamliao/work/elfin_humble_ws/install/` or `/tmp/elfin-planning-demand-v2/install-plan-opt*` (audit SHA/mtime before & after).
  - All temporary diagnostic patches/scripts/binaries and all outputs stay under `docs/status/evidence/planning_line1_diag_self_collision/20261211/`.

---

## 3. Work Packages & Exact Procedures

### WP-D0: P0 EEF ↔ Arm Link Self-Collision Audit (Mandatory First)

1. **SRDF & Archived ACM Matrix Audit**:
   - Parse `S20_with_camera.srdf`, `S30_with_camera.srdf`, and the actual archived `PlanningScene.allowed_collision_matrix` inside `A1..A8`, `B1..B6`, `A9`, `B7` (`pick`/`carry`/`retreat` scenes).
   - Output the complete `4 × 8` pair table (`{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame} × {elfin_base, elfin_link1..6, elfin_end_link}`): kinematic relation (`fixed-rigid` vs `movable across joint k..6`), SRDF `disable_collisions` entry, and archived `PlanningScene` ACM boolean value.
2. **URDF CAD / FCL Clearance Sweep (Separating `link5` from `link1..4` & `elfin_base`)**:
   - Using the archived URDF + FCL in an isolated standalone C++ MoveIt checker (same `PENETRATION_TOLERANCE_M` policy as `collision_policy.hpp`, AND raw zero-tolerance contact depth reported alongside!):
     - **Sweep 1 (`J6` full rotation check)**: Evaluate `J6 ∈ [-2π, +2π]` in `1°` increments (`721` states) at `(J1..J4=0, J5 ∈ {0, ±π/4, ±π/2, ±3π/4, ±π})` and at the SRDF `home`, `up`, `observe` poses. Record exact minimum signed distance / max penetration depth for every pair in `EEF × {elfin_link5, elfin_link4, elfin_link3, elfin_link2, elfin_link1, elfin_base}`.
     - **Sweep 2 (Random joint-limit sample)**: Evaluate `N = 10,000` seeded uniform samples within URDF joint limits (explicit seed `20261211`) to classify each of the 20 movable pairs into:
       - `ALWAYS_COLLIDING` (collides in `>99%` of states / CAD flange interference),
       - `NEVER_COLLIDING_IN_10K` (`0/10,000` collisions — note: sample bound only, not geometric impossibility proof),
       - `ACTIVELY_COLLIDABLE` (collides in genuine arm-fold poses, clear in healthy poses — **must NEVER be `reason="Never"`**!).
3. **14 Adopted 6-Leg Trajectories Native Self-Collision Audit (`<= 10 ms`)**:
   - **Behavioral Control D0-C1 (Original ACM Reproduction)**: Replay all `14` adopted 6-leg trajectories (`A1..A8`, `B1..B6`) using their exact archived `scene_cdr` ACM at `<= 10 ms` sampling (matching `ValidateRouteV2`). Required: `14/14` pass with `0` collisions (proves audit harness reproduces historical certification exactly).
   - **Behavioral Control D0-C2 (Positive Self-Collision Injection)**: Inject 2 known colliding synthetic states (one `suction_panel ↔ elfin_link3/4`, one `camera_link/mid360_mount_frame ↔ elfin_link3/4`) and verify the corrected-ACM checker rejects both with exact pair name & depth `> PENETRATION_TOLERANCE_M`.
   - **Audit Run D0-A1 (`link1..4 + elfin_base` Corrected ACM)** and **Audit Run D0-A2 (`link1..5 + elfin_base` Corrected ACM)**:
     - Strip ONLY the movable EEF↔arm exemptions from BOTH SRDF and the archived `PlanningScene.allowed_collision_matrix` (`A1`: `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame} × {elfin_link1..4}`; `A2`: `× {elfin_link1..5}`). Keep all other ACM entries (payload↔`suction_panel`, `elfin_base`↔`robot_pedestal`, base S20 adjacent pairs, fixed EEF-internal pairs) strictly unchanged!
     - Report per-box (`A1..A8`, `B1..B6`), per-leg (`align`, `pick_contact`, `pick_depart`, `carry`, `place_contact`, `place_depart`, `retreat`), per-pair: colliding sample count, colliding time fraction, max raw penetration depth (`mm`), count exceeding `PENETRATION_TOLERANCE_M`, worst `q`, and exact world contact coordinates.

### WP-D1: Line 1 Capability Diagnostic A — Are Untried Layer-2 Regions Solvable on `A9` and `B7`?

1. **D1-a (Stratified Layer-2 `PLACE` Local-Phase Probe, `<= 64` probes/case)**:
   - From the frozen `A9` and `B7` inputs (exact archived scenes, observed suction domain, admitted placement stream), collect admitted Layer-2 candidates across all untried Layer-2 support heights:
     - `A9`: `bottom ∈ {0.236, 0.266, 0.302}` (`depth 23..56`), stratified evenly across available `(bottom, depth)` buckets up to `64` unique `(position, contact)` probes.
     - `B7`: `bottom ∈ {0.24, 0.25, 0.27 (depth>=19), 0.30}` (`depth 19..63`), stratified up to `64` probes.
   - Run the standalone B0 diagnostic `operation_local_phase_replay` (`seed 0..7`, `2.0 s` budget, `50 ms/IK`, exact B0 logic) on each probe.
   - Report per `(case, bottom_m, depth_band)`: total probes, `PLACE_VALID` count (`branches > 0`), `place_entry:IK_FAILED` count, `place_departure:PATH_FAILED` count, collision/jump rejection counts, and TCP `(x, y, z)` range of passing vs failing probes.
2. **D1-b (Full-Chain Counterfactual Rehearsal on `A9` and `B7` under Layer-2-First / Height-Fallback Ordering)**:
   - Using an isolated in-memory driver wrapper (importing installed `install-plan-opt` without modifying a single file on disk!) that reorders upper placement priority so lower `support_height_m` (Layer 2) is explored ahead of higher `support_height_m` (Layer 3) — **keeping every other parameter byte-identical**: `32 slots`, `64 native`, `32 branches`, `1200 s` budget, `2 GiB` session cap, `seed0`, Atlas OFF, Wave A opt-in flag identical to original A/B runs, pinned unchanged B0 native binaries (`check_operation_local_phase`, `plan_snapshot_joint_path`, `validate_route_v2`).
   - Run **1 counterfactual full-chain preparation** on `A9` and **1** on `B7` (2 units total).
   - Required observations for each unit:
     - Terminal status (`PLAN_READY` vs `SEARCH_INCOMPLETE` + `terminal_reason`), wall time, consumed `slots/native/branches`, `native_regions` covered.
     - If `PLAN_READY`: full 6-leg native `<= 10 ms` `ValidateRouteV2` SHA-verified certificate, exact support ratio / centroid-in-hull / zero box overlap audit, nominal 6-leg & carry duration, max box tilt angle (`deg`), AND **WP-D0 corrected-ACM self-collision audit (`A1` & `A2`)** on the newly found 6-leg trajectory!
     - Preserve raw request/response CDRs + trace + logs under the evidence directory even if a unit fails.

### WP-D2: Line 1 Capability Diagnostic B — `PLACE` Entry & Departure Root-Cause Decomposition (128 Archived Failed Requests)

1. **Behavioral Controls D2-C1**:
   - Re-verify `10/10` existing local-phase controls (same as `planning_two_campaign_analysis/20261211/native_replay01`) on any standalone diagnostic binary used here.
2. **D2-a (`place_entry` Solvability Split on all `102` `entry_fail` Requests: `50` A9 + `52` B7)**:
   - **Probe E1 (Collision-Disabled High-Budget Multi-Start IK)**: Test the exact frozen `entry_world` TCP pose of all `102` requests with collision checking OFF, `64` deterministic Halton/Sobol seeds across URDF joint bounds, and `200 ms/seed` KDL budget (using standalone diagnostic binary).
     - Classification per request:
       - `NO_KINEMATIC_SOLUTION_64x200ms` (strong evidence of kinematic workspace/orientation boundary — still labeled as finite-KDL bound, not analytical impossibility proof);
       - `KINEMATIC_ONLY_FOUND` (exists collision-free? Then immediately run `valid(state)` collision check on found IK solutions under both original and D0-corrected ACM to split `SOLVER_BUDGET_OR_SEED_LIMITED` vs `IN_COLLISION_ONLY`).
   - **Probe E2 (Door-Side `-X` Legal Grasp Offset Counterfactual, Stratified `N = 20`: `10` A9 + `10` B7)**:
     - Pick 10 `entry_fail` requests from A9 and 10 from B7 spanning `entry_tcp_x` quartiles.
     - Keep the exact settled `place_box_world` pose fixed; shift the suction contact center within the **admitted observed box-top footprint** (verified by `check_observed_contact_footprint`, zero physical margin relaxation!) toward the container door (`min_x` legal contact center on the box top, reporting exact `Δx_tcp` shift in `mm`).
     - Replay through the exact B0 `PLACE` local checker (`8` seeds, `2.0 s`, collisions ON) and record how many of the `20` flip from `0` branches to `>= 1` valid `PLACE` branch (and whether `place_entry` passes while `place_departure` still fails!).
3. **D2-b (`place_departure` Counterfactual Retreat Height on all `26` `departure_fail` Requests: `14` A9 + `12` B7)**:
   - Replay all `26` archived `departure_fail` requests with every field byte-identical EXCEPT `exit_world`:
     - **Variant R1 (`+0.15 m`, `EXIT_EXTRA_LIFT_M = 0.0`)**: `exit_world = entry_world` (`0.20 m` unloaded above settled box top).
     - **Variant R2 (`+0.10 m`)**: `exit_world = release_tool + 0.10 m` (`0.15 m` unloaded above settled box top).
   - For every request that yields `>= 1` valid `PLACE` branch under `R1` or `R2`, also test a single B0 `retreat` connection (`exit_q -> start_joints`) on the archived `retreat` scene (unchanged B0 `plan_snapshot_joint_path`) to verify whether the lower unloaded retreat height actually connects back out of the ULD!

### WP-D3: Lightweight Client Function-Level Profile (`A9` Scene/Key Split for Immediate Line 3 Readiness)

- Run Python `cProfile` inside an isolated read-only harness replaying the exact `64` `materialize_candidate` (`candidate_scenes`) + `64` `intern_candidate` + `128` `SharedPhasePort.work_keys` (`work_key_compute`) inputs captured from `A9` (or 1 instrumented `A9` pass using recorded native responses so zero native wall wait pollutes Python CPU!).
- Report top-30 functions by `tottime` and `cumtime`, specifically breaking out:
  - `FrozenScenes._encode` / `exact_value` / `_message` (split by `octomap` vs `allowed_collision_matrix` vs `CollisionObject`),
  - `serialize_message` / `deserialize_message`,
  - `zlib.compress` / `zlib.decompress` / `pickle.dumps` / `pickle.loads`,
  - `pick` vs `carry` vs `retreat` share inside `build_operation_scenes`.
- **Mandatory disclaimer**: Explicitly label `cProfile` numbers as instrumented Python-call attribution only; do **not** extrapolate directly into uninstrumented wall-second savings claims.

---

## 4. Acceptance Criteria, Reliability & `not_evaluated` Rules

This is a **diagnostic & audit campaign** (no product edits, no default promotions). Acceptance requires **100% evidence integrity and decision-completeness**:

1. **Isolation & Integrity Gate (`G-DIAG-0`)**:
   - `0` modified/untracked files in `/home/adamliao/work/elfin_humble_ws/src/` and `/tmp/elfin-planning-demand-v2/src/`.
   - `0` SHA/mtime changes in `/home/adamliao/work/elfin_humble_ws/install/` and `/tmp/elfin-planning-demand-v2/install-plan-opt*`.
   - `0` modifications to any historical archive directory under `docs/status/evidence/planning_offline_*` or `planning_two_campaign_analysis` or `planning_trajectory_shape`.
   - `0` stray native/ROS processes left running after completion.
2. **Behavioral Control Gate (`G-DIAG-1`)**:
   - `D0-C1`: `14/14` original-ACM replays match historical zero-collision certification (`0` false positives).
   - `D0-C2`: `2/2` injected EEF↔arm-link self-collision states are rejected with exact pair name and depth `> PENETRATION_TOLERANCE_M`.
   - `D2-C1`: `10/10` local-phase replay behavioral controls pass.
   - Any newly produced `D1-b` `PLAN_READY` plan must pass exact 6-leg native `<= 10 ms` `ValidateRouteV2`, SHA verification, support ratio `>= 60%`, centroid-in-hull, and `0` box overlap.
3. **Sample-Size & `not_evaluated` Rules**:
   - Minimum sample counts: `D0` = `14/14` trajectories + `721` J6 sweep states + `10,000` random samples; `D1-a` = up to `64` stratified Layer-2 probes per case (if a case has fewer than `64` distinct Layer-2 candidates, exhaust all of them and record exact `N`); `D1-b` = `2` full-chain units (`A9`, `B7`); `D2-a` = `102/102` E1 probes + `20` E2 door-offset probes; `D2-b` = `26/26` R1/R2 probes; `D3` = `1` `A9` client profile (`64` scenes / `128` work keys).
   - **Reliability interpretation**: `D1-b` (`N = 2` cases: `A9`, `B7`) is a targeted diagnostic counterfactual, NOT a multi-workload statistical reliability gate. Even `2/2` `PLAN_READY` only proves Layer-2 solvability on these two failed states; it does not prove general 10-box completion rate across unseen box sequences.
   - **Explicit `not_evaluated` items**: Real robot hardware / Gazebo physics execution, suction-cup retention under payload tilt, multi-box load-bearing deformation, analytical complete IK infeasibility proof, and uninstrumented Line 3 wall speedup are all marked `not_evaluated`.

---

## 5. Required Artifacts & Dump Matrix

Primary evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/` (mirrored/linked cleanly from report in `/tmp/elfin-planning-demand-v2/docs/status/PLANNING_LINE1_DIAG_SELF_COLLISION_20261211.md`).

| Stage / WP | Trigger | Required Preserved Files |
|---|---|---|
| `WP-D0` SRDF/ACM & FCL sweep | Always | `d0_self_collision/srdf_acm_matrix.json`, `j6_sweep.json`, `random_10k_sweep.json`, `controls_c1_c2.json` |
| `WP-D0` 14-box trajectory audit | Always (all 14 + every colliding sample) | `d0_self_collision/trajectories_14_audit.json`, `d0_self_collision/colliding_samples/` (worst `q`, link pair, depth, world contact per box/leg) |
| `WP-D1` Layer-2 probes & counterfactuals | Always (preserve raw CDRs on both pass & fail) | `d1_layer2/a9_probes.json`, `d1_layer2/b7_probes.json`, `d1_layer2/a9_fullchain/` & `d1_layer2/b7_fullchain/` (raw request/response `.cdr.gz`, `trace`, certificate SHA, support check, D0 self-collision verdict, logs) |
| `WP-D2` 128 PLACE decomposition | Always | `d2_place_ik/controls_10.json`, `d2_place_ik/e1_102_unconstrained_ik.json`, `d2_place_ik/e2_20_door_offset.json`, `d2_place_ik/r1_r2_26_departure_retreat.json` |
| `WP-D3` Client `cProfile` | Always | `d3_client_profile/a9_profile_summary.json`, `d3_client_profile/a9_top50.txt` |
| Build / Audit / Integrity | Always | `diagnostic_binaries_manifest.json` (source commit, patches, build logs), `install_integrity_audit.json`, `verification.json`, `manifest.json` |

---

## 6. Downstream Decision Table (What This Unlocks Immediately Next)

| Measured Outcome | Immediate Next Action |
|---|---|
| `WP-D0`: `>= 1` adopted trajectory collides on EEF↔`elfin_link1..4` (or `link5` is clear across J6) | Freeze **P0 SRDF/ACM Self-Collision Repair** immediately (remove bogus `reason="Never"` on checkable movable EEF↔`elfin_link*` pairs in `S20_with_camera.srdf` & `S30_with_camera.srdf`, plus scene-load ACM guard) BEFORE any trajectory-shape or final 10-box scoring! |
| `WP-D1`: Layer-2 probes pass & `A9`/`B7` reach `PLAN_READY` under Layer-2-first ordering | Freeze **Line 1 Height-Fallback / Cross-Layer Scheduling** (graceful fallback to Layer 2 when high layer fails, without hard-locking `NATIVE_CAP=64` on one box top) + re-verify with corrected SRDF/ACM. |
| `WP-D2`: `R1 (+0.15 m)` rescues `>= 50%` of the 26 `departure_fail` cases and connects out, or `E2` rescues `entry_fail` | Include bounded retreat-height fallback (`+0.25 m` primary -> `+0.15 m` verified fallback, still 100% 6-leg certified) and/or door-side grasp-offset proposal in Line 1. |
| `WP-D3`: Confirms `octomap`/`ACM` uncached `exact_value(_message(tree))` + eager 3-scene build dominate `work_key_compute`/`candidate_scenes` | Immediately freeze **Line 2 (`Wave A2` producer tail + trace/RSS guard)** and **Line 3 (`Scene/Key` octomap/ACM caching + lazy `carry`/`retreat` scenes)** with exact target baselines. |
