# P0-A Tool-vs-Arm Self-Collision Repair Plan (SRDF + Fail-Closed ACM Guard + Clean Safety Baseline)

- **Date**: 2026-12-11
- **Status**: `dispatch_ready` (direct handoff to `codex / gpt-6-astra` Astra high; no `agent_notify` / `OPEN.md` mailbox row)
- **Worktree**: `/tmp/elfin-planning-demand-v2` (branch `perf/planning-demand-digests-20261210`)
- **Base revision**: `f6d12270d4ee85676ebb5bf5176ca703a6de5363` (clean worktree)
- **Scope**: **P0-A** — remove the 20 blanket movable tool↔arm SRDF exemptions, document & verify fixed-assembly geometry, install one shared fail-closed ACM policy guard across all C++ and Python scene boundaries, tighten legacy `DEFAULT_TOUCH_LINKS`, and establish a verified self-collision-safe baseline (`P0A_base`) for immediate Line 2 (Wave A2) & Line 3 (Scene/Key) acceleration.
- **Explicitly Deferred to P0-B (User Ruling 2026-12-11)**: Splitting `suction_panel` (`p04` suction-cup contact face vs `p01/p02/p03/p05` frame) into separate URDF links is out of scope for P0-A to avoid sensor/self-filter/Gazebo coupling delays.

---

## 1. Normative Policy (User-Approved 2026-12-11)

Principle: **Check by default; exempt only assembly contacts with an explicit, verified kinematic and geometric reason.** (Aligned with [2026-12-11_1813_tool-collision-policy-guidance.md](file:///home/adamliao/work/elfin_humble_ws/docs/agents/reviews/2026-12-11_1813_tool-collision-policy-guidance.md), [2026-12-11_1809_selfcollision-conclusion-review.md](file:///home/adamliao/work/elfin_humble_ws/docs/agents/reviews/2026-12-11_1809_selfcollision-conclusion-review.md), and [PLANNING_LINE1_DIAG_SELF_COLLISION_20261211.md](file:///tmp/elfin-planning-demand-v2/docs/status/PLANNING_LINE1_DIAG_SELF_COLLISION_20261211.md).)

| Collision Pair Group | Required Policy | Rationale |
|---|---|---|
| `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame}` × `{elfin_base, elfin_link1, elfin_link2, elfin_link3, elfin_link4, elfin_link5}` (24 pairs) | **CHECKED (`allowed=False`, never `ALWAYS` / `reason="Never"`)** | Relative motion across `elfin_joint1..6`; `9/14` historical and `2/2` new `A9/B7` trajectories penetrated `link2/link3` up to `317 mm`. `link5` crosses active `elfin_joint6`; `0/10,000` random samples is NOT a safety proof. |
| `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame}` × `{elfin_link6, elfin_end_link}` (8 pairs) & fixed internal tool pairs (6 pairs) | **Exempt ONLY after one-time assembly geometry audit** | All connected solely by `fixed` joints in URDF (`elfin_link6 -> elfin_end_link -> suction_panel -> eef_mount_adapter -> camera_link / mid360_mount_frame`). Must re-verify whenever tool CAD or extrinsics change. |
| Four tools × `{container, world, non-target cargo, unknown voxels}` | **CHECKED** | Tool volume must participate in obstacle avoidance. |
| `suction_panel` / `suction_contact_frame` × current target box | **Scoped contact phases only** (`SUCTION_TOUCH_LINKS = ("suction_panel", "suction_contact_frame")`) | Retain existing contact footprint/normal/departure checks; never exempt `elfin_link1..6`, `eef_mount_adapter`, `camera_link`, or `mid360_mount_frame` against the carried box. |

**Existing 1 mm numerical tolerance (`collision_policy.hpp`) stays unchanged** (`CONDITIONAL` contact predicate, never `ALWAYS`). Note MoveIt performs unpadded self-collision checks; ordinary padding does not add tool↔arm clearance.

---

## 2. Work Packages & Exact Source Touchpoints

### WP-P0A.1: SRDF Repair (`luggage_description`) & One-Time Assembly Geometry Verification

1. **Edit [`src/luggage_description/config/S20_with_camera.srdf`](file:///tmp/elfin-planning-demand-v2/src/luggage_description/config/S20_with_camera.srdf#L53-L97)** and **[`src/luggage_description/config/S30_with_camera.srdf`](file:///tmp/elfin-planning-demand-v2/src/luggage_description/config/S30_with_camera.srdf#L57-L101)**:
   - Remove all **20 blanket movable exemptions**: `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame} × {elfin_link1, elfin_link2, elfin_link3, elfin_link4, elfin_link5}`.
   - Keep `elfin_base` unchecked-exemption-free (checked against all 4 tools).
   - Retain documented fixed-assembly pairs (`Adjacent` / `Default` with explicit comment noting fixed-joint assembly chain from `elfin_link6`) for `{suction_panel, eef_mount_adapter, camera_link, mid360_mount_frame}` internal pairs and `× {elfin_link6, elfin_end_link}`.
   - Also check `S20_with_camera.srdf` base S20 pairs (`L40-51`) vs `S30_with_camera.srdf` (`L42-55`) — do NOT weaken any base arm self-collision pairs.
2. **One-Time Fixed-Assembly Geometry Verification**:
   - Inspect the exact URDF fixed-joint chain and FCL contact/distance between every retained fixed-assembly pair (`8 + 6 = 14` pairs) on S20 (and S30 if S30 URDF expands cleanly without missing assets; otherwise explicitly mark S30 FCL geometry scan `not_evaluated` while auditing S30 SRDF XML & fixed-joint topology!).
   - Record raw FCL signed distance / contact depth per fixed pair in `assembly_geometry_audit.json` so retained exemptions are backed by measured evidence rather than assumption.
3. **Do NOT Forge Pinned Deploy/Calibration Receipts**:
   - `robot_poses.baseline_update.yaml`, `robot_poses.sim_deploy_update.yaml`, and `deploy_asset_manifest.yaml` pin the historical SRDF SHA `3cfac36d...`. Do **NOT** silently rewrite those historical receipts in P0-A; disclose in the report that SRDF-pinned deploy/atlas receipts are now intentionally invalidated until explicitly re-qualified. If any existing unit test checks live `S20_with_camera.srdf` against a deploy manifest, report it transparently rather than forging the receipt.

### WP-P0A.2: Single Shared Fail-Closed Tool-vs-Arm ACM Policy Guard (C++ & Python)

Editing SRDF alone does **NOT** protect against stale/cached/archived `PlanningScene` snapshots whose `allowed_collision_matrix` still carries `allowed=True` on movable tool↔arm pairs. Install **one canonical policy definition** (single source of truth; no drifting copy-pasted lists) and invoke it fail-closed at every scene boundary:

1. **Canonical Policy Module**:
   - **C++ header**: `src/luggage_planning/include/luggage_planning/tool_arm_acm_policy.hpp` (or cleanly integrated alongside `collision_policy.hpp`):
     - `kToolCollisionLinks = {"suction_panel", "eef_mount_adapter", "camera_link", "mid360_mount_frame"}`
     - `kMovingArmCollisionLinks = {"elfin_base", "elfin_link1", "elfin_link2", "elfin_link3", "elfin_link4", "elfin_link5"}`
     - `requireToolArmSelfCollisionChecked(const planning_scene::PlanningScene& scene)`:
       - First check the loaded `RobotModel` link list: for every pair `(a, b)` where `a ∈ kToolCollisionLinks`, `b ∈ kMovingArmCollisionLinks`, and both links exist in `scene.getRobotModel()`:
         - Query the effective ACM decision from `scene.getAllowedCollisionMatrix()` (`getEntry(a, b, type)` AND `getDefaultEntry(a, def)` / `getDefaultEntry(b, def)` — explicitly verifying that **`getAllowedCollision(a, b, type)` NEVER resolves to `AllowedCollision::ALWAYS`**, whether via explicit pair entry OR via `default_entry`!).
         - Note: `AllowedCollision::CONDITIONAL` (installed later for the 1 mm contact-tolerance predicate) is distinct from `ALWAYS` and stays permitted; `ALWAYS` fails closed!
         - On violation, throw `std::invalid_argument("TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:" + a + "/" + b)`.
   - **Python module**: `src/luggage_planning/luggage_planning/joint_operation/tool_arm_acm_policy.py` (with identical constants + `validate_tool_arm_acm(acm)`):
     - Checks both `entry_names`/`entry_values` matrix AND `default_entry_names`/`default_entry_values` (a `default_entry = True` for a tool or moving arm link that is not explicitly overridden to `False` for every required pair MUST fail closed!).
     - Raises `ValueError(f"TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:{a}/{b}")` on any violation.
     - Also provides **one explicit offline-only helper** `derive_corrected_scene_acm(scene_msg)` (returning a **new copy** with the 24 pairs explicitly set to `False` and never mutating the input; callers MUST recompute `scene_content_hash` / `identity` and record provenance). **Never invoke auto-correction inside live planners, validators, or postprocessors.**
2. **Enforce at ALL 5 C++ Scene-Load Boundaries**:
   - [`operation_local_checker.hpp:74`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/include/luggage_planning/operation_local_checker.hpp#L74) (right after `scene_.setPlanningSceneMsg(req.scene)`)
   - [`snapshot_scene_cache.hpp:72`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/include/luggage_planning/snapshot_scene_cache.hpp#L72) (covers `SnapshotToolIK` and all cache consumers right after `setPlanningSceneMsg(message)`)
   - [`snapshot_joint_path_node.cpp:285`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/src/snapshot_joint_path_node.cpp#L285) (right after `scene->setPlanningSceneMsg(snapshot)`)
   - [`validate_route_node.cpp:167`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/src/validate_route_node.cpp#L167) (check boolean return of `setPlanningSceneMsg(scene_msg)` AND call `requireToolArmSelfCollisionChecked(*scenes.back())`; return `SCENE_LOAD_FAILED` / `INVALID_REQUEST` with explicit `TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:...` detail)
   - [`trajectory_postprocess_worker.cpp:69`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/src/trajectory_postprocess_worker.cpp#L69) (right after `scene.setPlanningSceneMsg(message)`)
3. **Enforce at ALL Python Scene Boundaries**:
   - [`scenes.py`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/joint_operation/scenes.py#L82-L107): call `validate_tool_arm_acm(scene.allowed_collision_matrix)` inside `build_operation_scenes` (before cloning/resetting payload contacts) and inside `validate_phase_payloads` (`_validate_payload_contacts`).
   - [`trajectory_postprocess/scene_bridge.py:146-169`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/trajectory_postprocess/scene_bridge.py#L146-L169): call `validate_tool_arm_acm(acm)` inside `export_scene` before emitting `disable_collisions` for Tesseract.
   - Audit `target_geometry_prefilter.py` and `moveit_state_validity.py`: verify neither adds or silently tolerates a tool↔arm `ALWAYS` exemption (add `validate_tool_arm_acm` at scene intake if it consumes full scenes directly).

### WP-P0A.3: Legacy `DEFAULT_TOUCH_LINKS` Tightening & Normative Doc Update

1. Tighten [`planning_scene_client.py:45-50`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/luggage_planning/motion/planning_scene_client.py#L45-L50) `DEFAULT_TOUCH_LINKS` from `("suction_panel", "suction_contact_frame", "elfin_link6", "elfin_link5")` to `("suction_panel", "suction_contact_frame")` (matching `SUCTION_TOUCH_LINKS` in `scenes.py:18` and `SUCTION_INTERFACE_TOUCH_LINKS` in `moveit_state_validity.py:62`).
2. Update [`test_vacuum.py:501-504`](file:///tmp/elfin-planning-demand-v2/src/luggage_planning/test/test_vacuum.py#L501-L504) (and add an explicit assertion that `elfin_link5` and `elfin_link6` are NOT in `DEFAULT_TOUCH_LINKS` and NOT exempted against `pickup_box`).
3. Update [`docs/architecture/collision_policy.md`](file:///tmp/elfin-planning-demand-v2/docs/architecture/collision_policy.md) in the same commit with a concise normative section documenting:
   - Tool-vs-moving-arm required checks (24 pairs),
   - Fixed-assembly exemption verification rule,
   - Fail-closed scene ACM enforcement (including `default_entry` rule and historical-archive derivation rule),
   - Scoped `touch_links` contract and explicit P0-B deferred item (`suction_panel` `p04` split).

---

## 3. Isolated Build, Test & Verification Procedure

- **Environment**: `source /tmp/elfin-planning-demand-v2/scripts/setup/env.sh` (ROS `/usr/bin/python3`), `taskset -c 10,11`, isolated `ROS_DOMAIN_ID=224`, `PYTHONNOUSERSITE=1`, Atlas OFF, zero Gazebo/hardware.
- **Isolated Build** (in `/tmp/elfin-planning-demand-v2`; ZERO writes to `/home/adamliao/work/elfin_humble_ws/install/` or `install-plan-opt-base`):
  ```bash
  source /tmp/elfin-planning-demand-v2/scripts/setup/env.sh
  source /home/adamliao/work/elfin_humble_ws/install/setup.bash
  cd /tmp/elfin-planning-demand-v2
  colcon --log-base log-plan-opt build \
    --build-base build-plan-opt \
    --install-base install-plan-opt \
    --packages-select luggage_description luggage_planning \
    --executor sequential \
    --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
  ```
- **Runtime Sourcing Order** (crucial: `install-plan-opt` MUST shadow both `luggage_description` SRDF and `luggage_planning` binaries/Python!):
  ```bash
  source /tmp/elfin-planning-demand-v2/scripts/setup/env.sh
  source /home/adamliao/work/elfin_humble_ws/install/setup.bash
  source /tmp/elfin-planning-demand-v2/install-plan-opt/setup.bash
  ```
  Verify `ament_index` resolves `luggage_description` and `luggage_planning` to `/tmp/elfin-planning-demand-v2/install-plan-opt/share/...` before running any test or replay!

---

## 4. Decision-Complete Acceptance Gates

### `G0-P0A`: Isolation, Cleanliness & Provenance
- Primary workspace `/home/adamliao/work/elfin_humble_ws`: **`task_src_delta == 0`** (compare pre-run and post-run `git status`; do not touch pre-existing unrelated untracked files), **`0` changes** under `/home/adamliao/work/elfin_humble_ws/install/`.
- Frozen baseline `/tmp/elfin-planning-demand-v2/install-plan-opt-base`: `0` SHA/mtime changes.
- All historical evidence directories (`planning_offline_*`, `planning_two_campaign_analysis`, `planning_trajectory_shape`, `planning_line1_diag_self_collision`): `0` changes.
- Clean commits on `/tmp/elfin-planning-demand-v2` (`perf/planning-demand-digests-20261210`); `0` stray native/ROS processes left running.

### `G1-P0A`: Behavioral Controls & Installed Test Suites (All Mandatory, `0` Failures)
1. **Installed test suites**: Run `ctest` (C++ tests in `build-plan-opt/luggage_planning` & `luggage_description`) and full installed `pytest` suites for `luggage_description` and `luggage_planning` (`0` failures; if any pre-existing deploy-manifest test trips strictly on the intentionally-changed SRDF SHA, document it transparently and inspect before touching anything).
2. **New Behavioral Controls (`test_p0a_tool_arm_self_collision.cpp` + `test_p0a_tool_arm_acm_policy.py` + live isolated-service control script)**:
   - **`C1` (Positive Self-Collision Rejection Across All 5 Native Services)**: Known colliding states (`suction_panel ↔ elfin_link3`, `camera_link ↔ elfin_link3`, `eef_mount_adapter ↔ elfin_link3`, `mid360_mount_frame ↔ elfin_link3`) rejected by `operation_local_checker`, `SnapshotToolIK`, `plan_snapshot_joint_path`, `validate_route_v2`, and `trajectory_postprocess_worker` under the P0-A SRDF + corrected ACM.
   - **`C2` (Admissible State Acceptance Across All 5 Native Services)**: Known collision-free state (e.g., `observe` / valid pick-carry-place pose) accepted by all 5 under P0-A SRDF + corrected ACM.
   - **`C3` (Fail-Closed Stale/Bad ACM Rejection Across ALL 7 Boundaries)**:
     - Explicit pair exemption (`suction_panel ↔ elfin_link3 = True`, AND `mid360_mount_frame ↔ elfin_link5 = True`, AND `suction_panel ↔ elfin_base = True`) refused with `TOOL_ARM_ACM_EXEMPTION_FORBIDDEN` by ALL 5 native services + `scenes.py` + `scene_bridge.py`.
     - Default exemption (`default_entry_names=["suction_panel"], default_entry_values=[True]` with no explicit `False` override for `elfin_link3`) refused fail-closed by ALL 7 boundaries.
   - **`C4` (Historical 14-Trajectory Negative Regression Control)**:
     - Replay all `14` archived trajectories (`A1..A8`, `B1..B6`) against the live P0-A `validate_route_v2` binary using explicitly derived corrected-ACM scene copies (new identity/SHA, original archives untouched).
     - Required verdict: **exact `9/14` REJECTED (`A2, A3, A4, A5, A7, A8, B2, B4, B5`)** and **`5/14` PASSED (`A1, A6, B1, B3, B6`)** — `14/14` agreement with `WP-D0`!
     - Also test feeding 1 unmodified historical `scene_cdr` directly into P0-A `validate_route_v2` and verify **fail-closed refusal** (`TOOL_ARM_ACM_EXEMPTION_FORBIDDEN`).
   - **`C5` (Touch-Links & Fixed-Assembly Preservation)**:
     - Scoped `suction_panel ↔ target_box` contact remains allowed during pick/carry/place; `carried_box ↔ elfin_link5`, `carried_box ↔ elfin_link6`, `carried_box ↔ camera_link`, `carried_box ↔ mid360_mount_frame` remain checked (reject colliding carried-box poses!).
     - Fixed-assembly exemptions (`suction_panel ↔ elfin_end_link`, `suction_panel ↔ elfin_link6`, etc.) stay valid and backed by `assembly_geometry_audit.json`.

### `G2-P0A`: Replanned Whole-Chain Certification Under P0-A Safety Model (Establishing Clean `P0A_base`)
- **Non-scored rehearsal first**: Verify isolated P0-A native services (`check_operation_local_phase`, `plan_snapshot_joint_path`, `validate_route_v2`, `refine_snapshot_tool_target`) boot cleanly with `luggage_description` P0-A SRDF (`ament_index` verified) and pass readiness checks before scoring.
- **Workload Matrix (`5` full-chain units under P0-A SRDF + P0-A native binaries + explicitly derived corrected-ACM scenes, Atlas OFF, default `prune_certified_layout_ties=False`, original `1200 s / 32 slots / 64 native / 32 branches / 2 GiB`)**:
  1. **Single-box baseline cohort (`3` units)**: Archived `inputs03` (`2.01 m` ceiling) with native `seed0`, `seed1`, `seed2` — establishes our **frozen `P0A_base` baseline** for upcoming Line 2 (Wave A2) & Line 3 (Scene/Key) A/B acceleration!
  2. **Previously self-colliding multi-box replanning cohort (`2` units)**: Archived states of **`A2`** and **`B2`** (both failed D0 self-collision audit historically, `B2` with `297.4 mm` depth across `link2` & `link3`) with `seed0` — proves the planner can actively replan around tool↔arm collisions under P0-A!
- **Required Observations & Thresholds**:
  - **Mandatory pass**: `3/3` `inputs03` (`seed0/1/2`) reach `PLAN_READY` AND `2/2` (`A2`, `B2`) reach `PLAN_READY` (if any unit fails to find a collision-free plan under the tighter safety model, preserve full failure artifacts and report honestly — NEVER weaken P0-A or relax budgets to force a pass!).
  - **Safety & Integrity (100% hard bar on every `PLAN_READY` unit)**:
    - Full 6-leg native `<= 10 ms` `ValidateRouteV2` PASS with P0-A ACM guard active;
    - `0` SHA errors, `0` time closure error (`<= 1e-6 s`);
    - Independent D0-style self-collision double-check confirms **`0` tool↔`elfin_base/link1..5` collisions** (`> 1 mm` AND report raw zero-tolerance minimum distance!);
    - For `A2` and `B2`: exact support ratio `>= 60%`, centroid in support hull, `0` box overlap.
  - **Recorded Metrics (No Speedup Bar in P0-A — Baseline Capture Only)**:
    - Total callback wall time, first-certificate time, winning 8-dim layout score & time, exclusive stage breakdown (`placement_frontier`, `work_key_compute`, `candidate_scenes`, `candidate_intern`, `local_*`, `connection`, `certification`), peak RSS / HWM, raw trace bytes, nominal 6-leg & carry duration, max box tilt angle (`deg`).
- **Reliability & `not_evaluated` Statement**:
  - `N = 5` (`3` `inputs03` seeds + `2` multi-box replan states) demonstrates behavioral repair, stale-ACM fail-closed enforcement, and replanning feasibility on these 5 cases (`AND` over 5 units is a smoke/baseline qualification, NOT a statistical multi-workload completion-rate proof).
  - Explicitly mark `not_evaluated`: real hardware / Gazebo execution, P0-B `suction_panel` `p04` link split, suction retention under payload tilt, S30 full-chain planning, Line 2 / Line 3 speedup, and full 10-box sequential completion under P0-A.

---

## 5. Required Artifacts & Dump Matrix

Primary evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/`
Report: `/tmp/elfin-planning-demand-v2/docs/status/PLANNING_P0A_SELF_COLLISION_REPAIR_20261211.md`

| Stage | Trigger | Required Preserved Files |
|---|---|---|
| Assembly audit | Always | `assembly_geometry_audit.json` (S20 fixed-assembly FCL clearances + S20/S30 SRDF diff & SHA) |
| `G1-P0A` controls | Always | `g1_controls/ctest_pytest.log`, `g1_controls/c1_c2_c3_c5_results.json`, `g1_controls/c4_14_trajectories_audit.json`, `g1_controls/stale_acm_refusal.json` |
| `G2-P0A` replanning (`5` units) | Always (preserve on both pass & fail) | `g2_replan/{inputs03_seed0,inputs03_seed1,inputs03_seed2,A2_seed0,B2_seed0}/` (derived corrected input scene + provenance, raw request/response `.cdr.gz`, trace, 6-leg certificate SHA, self-collision double-check JSON, stage breakdown JSON, RSS log, service logs) |
| Failed attempts | Any failed rehearsal/build/run | `failed_attempts/` (preserved untouched, indexed in `failed_attempts.json`) |
| Integrity & manifest | Always | `install_integrity_audit.json`, `process_cleanup_audit.json`, `verification.json`, `manifest.json` |

---

## 6. Immediate Next Step After P0-A Closes

As soon as `G0/G1/G2-P0A` pass and `P0A_base` is frozen:
1. **Freeze & execute Acceleration Wave (Line 2 + Line 3)** directly against `P0A_base`:
   - **Line 2 (Wave A2 + Trace/RSS Guard)**: Cross-region `nominal_anchors` + `upper->floor` `rebind_support`-safe descendant lower-bound pruning BEFORE `propose_contacts`/`contact_quality`/`FrontierCursor`, plus independent response-trace/RSS capacity guard and multi-box tight-corner coverage regressions.
   - **Line 3 (Scene/Key Reuse — guided by WP-D3 measurement!)**: Base-scene unchanged `CollisionObject` (`746` occupied voxel boxes) tree/message reuse eliminating the `63.9M` `_field_tree` / `28.3M` `_message` churn, plus lazy `carry`/`retreat` scene materialization (building `carry`/`retreat` ONLY after `PICK`/`PLACE` local witnesses succeed!).
2. Once planning iteration speed is cut down and RSS is bounded, proceed to **Line 1** (height-fallback Layer-2 scheduling + `+0.15 m` bounded retreat fallback) and **Trajectory Shape + Wave B** on the clean, fast P0-A stack.
