# Planning Track 1 + Track 2 Optimization Plan (No Atlas)

- Parent task: `PLANNING-NO-ATLAS-OPT-20261210`
- Worktree & branch: `/tmp/elfin-planning-demand-v2` on `perf/planning-demand-digests-20261210`
- Base revision: `2a072a35c102fac44965027a5ff39d11c72a04b8` (product sources identical to `0bb39929` / `9cf75426`)
- Assigned owner: `eng` / `codex` / `gpt-6-astra` (**Astra high**)
- Approved scope: User locked **Track 1** (`T1-CLIENT-REUSE`) + **Track 2** (`T2-APERTURE-BRANCH`), strictly **without Atlas** (`A0` baseline anchor). Track 3 (shared prefix / concurrent two-phase execution / branch-cap policy) is **out of scope** for this plan.

## 1. Frozen Baseline and Non-Negotiable Constraints

1. **Baseline anchor (`A0`, Atlas OFF)**:
   - Input cohort: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_optimization_0_4/20261209/recapture/inputs03` (manifest SHA-256 `41ef98f7430e0035ce23edb7508292504aa5a3c241f0026091ea003b24f9f248`, `--case 0`, archived ULD ceiling `2.01 m`). Never mix archived `2.01 m` scenes with current `2.117 m` deploy scenes.
   - Replay profile (exact match to `2a072a35` `A0`):
     `--backend eit_star --pipeline-mode reference --identity-reuse --candidate-expansion demand --contact-quality-reuse --placement-policy priority --interface v2 --routing ordered --direct-check off --session-max-bytes 2147483648 --domain 224 --cpus 10 11`, `SearchSession.default_memory_mode = 'event'`, original `1200 s` request budget, `32/64/32` quotas, original improvement window, **no** `install-step0-resources` Atlas overlay (`A0` resolver).
   - Reference `A0` measurements at `2a072a35` (for context; every scored A/B gate below also runs fresh matched alternating paired controls on the same host):
     - `seed0_A0`: wall `318.554 s`, first cert `10.495 s`, valid certs `24`, nominal `60.018 s`, peak RSS `1299.879 MiB`, `edge3` native `85.18 s` (42 calls; 30 with `max_delta >= 2.0 rad` = `72.71 s`).
     - `seed1_A0`: wall `343.883 s`, first cert `12.968 s`, valid certs `25`, nominal `63.254 s`, peak RSS `1294.281 MiB`, `edge3` native `85.79 s` (39 calls; 34 with `max_delta >= 2.0 rad` = `83.51 s`).
     - `seed2_A0`: wall `359.752 s`, first cert `13.128 s`, valid certs `28`, nominal `59.009 s`, peak RSS `1335.133 MiB`, `edge3` native `93.60 s` (43 calls; 38 with `max_delta >= 2.0 rad` = `84.47 s`).
     - Shared selected 8-dim `layout_comparison_key`: `[False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16]`.
2. **Isolation, interpreter, and build**:
   - Use ROS system Python `/usr/bin/python3` after `source scripts/setup/env.sh` (conda deactivated).
   - Build strictly inside `/tmp/elfin-planning-demand-v2` into isolated bases (`build-plan-opt`, `install-plan-opt`, `log-plan-opt`):
     ```bash
     source scripts/setup/env.sh
     colcon --log-base log-plan-opt build \
       --build-base build-plan-opt \
       --install-base install-plan-opt \
       --packages-select luggage_planning \
       --executor sequential \
       --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
     ```
   - Before editing `src/`, snapshot the clean `2a072a35` isolated installation to `install-plan-opt-base` (or build cleanly into `install-plan-opt-base` at `2a072a35`) so matched alternating A/B runs compare clean `B0` vs `T1` (and `T1` vs `T2`) on identical machine conditions without rebuilding between alternating runs.
   - **Zero writes to primary `/home/adamliao/work/elfin_humble_ws/install/`, zero Gazebo runs, zero production default promotion.** Fingerprint primary `install/` before and after each campaign; disclose any external drift honestly without rolling it back.
3. **Safety and verification invariants (must NEVER be relaxed)**:
   - Preserve final native whole-chain certification (`ValidateRouteV2`), `10 ms` controller-interpolated sampling, `PENETRATION_TOLERANCE_M`, endpoint FK checks, `has_plane_witness`, ordered aperture passage constraints, `unknown` semantics, and raw joint winding (no `2*pi` wrapping).
   - Preserve `1200 s` request budget, `32/64/32` quotas, improvement window, and `2 GiB` session memory cap. Do **not** manufacture speedups by shortening windows, lowering caps, or skipping certification.
   - **No execution authorization, reliability, or bin-capacity claim** may be made from this 3-seed single-scene cohort.

## 2. Subtask Decomposition

| ID | Owner (`agent/model`) | Depends on | Base revision | Bounded scope | Primary gate |
|---|---|---|---|---|---|
| `T1-CLIENT-REUSE` | `codex/gpt-6-astra` (Astra high) | `none` | `2a072a35` (plan commit tip) | Deterministic zero-search-semantics-change client, CDR `array('B')`, frozen request scene/identity/cert decode reuse, `SharedPhasePort` round-trip removal, `placement_frontier` binding/loop cleanup, bounded `_fit` hygiene | `G1-T1` behavioral + `G2-T1` 3-seed alternating A/B (`>=40%` non-native cut, `>=18%` total wall cut, zero layout/cert drift) |
| `T2-APERTURE-BRANCH` | `codex/gpt-6-astra` (Astra high) | `T1-CLIENT-REUSE` | `T1-CLIENT-REUSE` passing commit | WP-2.0 offline counterfactual cohort proof on archived `edge0..3`/`edge1` -> WP-2.1 out-of-container branch alignment & multi-branch continuity ranking in `aperture.py` (no hard pruning, full fallback) | `G1-T2` counterfactual proof + `G2-T2` behavioral + `G3-T2` 3-seed alternating A/B (`>=25%` connection cut vs T1; target `>=35%` cumulative wall cut vs `B0/A0`) |

---

## 3. Subtask `T1-CLIENT-REUSE`: Zero-Semantics-Change Client & Scene/Wrapper Optimization

### 3.1 Technical Scope (Bounded Work Packages)

1. **WP-1.1 — `array('B')` fast path for `uint8[]` `scene_cdr` ROS setters**:
   - Replace `list(snapshot.scene_cdr)` with fresh `array.array('B', snapshot.scene_cdr)` in `connection.py` (`L165`), `ik.py` (`L69`), and any other `scene_cdr` message setter in `luggage_planning/joint_operation/` (e.g., `view_owner.py`).
   - Rationale: ROS2 generated `_plan_snapshot_joint_path_v2.py:238-259` bypasses two O(N) Python generator assertions (`101M` calls in `profile01` on `866 KB` CDR) when passed `array.array('B')`.
   - Invariant: Fresh `array('B')` per request (no shared mutable buffer aliasing); serialized wire CDR must be byte-identical to `list(snapshot.scene_cdr)`.
2. **WP-1.2 — Request-owned frozen base scene, semantic identity & phase/cert reuse**:
   - Add a cohesive, single-responsibility request-scoped frozen scene helper/owner (keep modules small and focused; do not bloat `preparation.py` or `search_session.py`):
     - Decode the immutable baseline `snapshot.scene_cdr` once per unique immutable `bytes` payload within a request; compute and retain immutable per-obstacle semantic digests keyed by exact content verification without exposing aliased mutable `PlanningScene` messages.
     - Eliminate redundant full-scene `deserialize_message` + per-`CollisionObject` `serialize_message` (`100,672` calls in `profile01`) in `search_keys.py` (`RequestInputKeys`) and `scene_identity.py` (`SceneIdentity`) for unchanged base obstacles when deriving candidate phase scenes (`scenes.py:build_operation_scenes`).
     - Eliminate the `build_phase_query -> serialize_message(query) -> deserialize_message(query_cdr)` double round-trip in `shared_search_ports.py` (`L54, L96`) / `endpoints.py` (`L40`) / `phase_endpoints.py` while keeping immutable per-call isolation (a call mutating `request_id`/`budget_s`/`seed_indices` must never mutate cached templates or other calls).
     - Eliminate repeated 3-scene `deserialize_message` (`7.74 s` uninstrumented on 84 scenes) and 3× `deepcopy(allowed_collision_matrix)` in `certification.py` (`L202-L210`) / `scenes.py` (`validate_phase_payloads`), while preserving **complete** validation of payload geometry, ACM policy, headers, and actual transmitted `ValidateRouteV2.Request` fields; avoid redundant full-request `serialize_message` only if exact `raw_request` recording and `certificate_id = sha256(raw_request + raw_response)` remain 100% intact.
   - Invariant: **Any** mutation to raw scene bytes, header/frame fields, world obstacles, attached objects, or ACM entries **must** produce a distinct semantic key / cache miss and fail validation where previously rejected. Never trust a caller-supplied hash alone.
3. **WP-1.3 — `placement_frontier` binding & generator churn cleanup**:
   - In `placement_frontier.py` (`FrontierCursor._snapshot_binding` `L359-L366`, `_events` `L372-L450`, and `compact_placements`), eliminate per-`advance` recomputation of `repr(geometry_descriptor)` and `self.geometry.digest()` (`56,830` calls in `profile01`) and avoidable Python object/hash/deepcopy churn in `_events` while keeping **exact tamper/rebind detection** on every `advance` (swapping array objects, surface/volume refs, descriptor, origin, resolution, container, release_gap, margin, or geometry must still raise/refuse).
   - Invariant: Exact same generated candidate set, exact `(priority, slot_id)` ordering, exact resumable yield/cancellation/quota behavior.
4. **WP-1.4 — Bounded `_fit` / `event_memory` rescan hygiene (optional, only if zero-regression)**:
   - Keep `event` memory mode, exact `2 GiB` cap enforcement, eviction policy, and shadow checks unchanged. Only skip redundant full rescans in `search_session.py:_fit` when no tracked container/root has mutated since the last verified measurement.

### 3.2 `T1-CLIENT-REUSE` Acceptance Gates (Decision-Complete)

- **Pre-scoring rehearsal (unscored, bounded `<= 120 s` wall)**:
  - Run one readiness-only startup/teardown rehearsal (`readiness01`) on `install-plan-opt` verifying all imported `luggage_planning.*` paths resolve inside `install-plan-opt`, all 3 native nodes (`grasp_local_check_node`, `snapshot_joint_path_node`, `validate_route_node`) start cleanly, answer ready, and exit cleanly (`0` stray processes). Pre-first-unit startup failures consume no seed and are logged separately as evidence.
- **Gate `G1-T1` — Installed Behavioral Controls (`100%` pass, 0 failures, behavioral only — no source-text grep tests)**:
  - Run `planning_step0_installed_controls.py` plus focused suites bound to `install-plan-opt`:
    `test_operation_atlas_identity.py`, `test_demand_identity.py`, `test_contact_quality_reuse.py`, `test_request_input_reuse.py`, `test_request_key_ownership.py`, `test_prior_scene_decode_cache.py`, `test_private_scene_reuse.py`, `test_joint_operation_scenes.py`, `test_joint_operation_certification.py`, `test_joint_operation_connection.py`, `test_joint_operation_ik_recording.py`, `test_operation_local_phase.py`, `test_frontier_cursor.py`, `test_placement_frontier.py`, `test_event_memory.py`, `test_search_session.py`, `test_step1b_observability_and_direct_deps.py`.
  - Add and pass behavioral tests (`test_track1_client_reuse_controls.py`) verifying:
    1. Byte-identical CDR output for `array('B')` vs `list(bytes)` on `PlanSnapshotJointPathV2`/`V3` and `RefineSnapshotToolTargetV2`, plus non-aliasing under request mutation;
    2. Single-field mutation invalidation (world obstacle pose/size, obstacle header/frame, attached payload, ACM entry, default ACM) causes distinct `RequestInputKeys`/`SceneIdentity` digests and triggers `validate_phase_payloads` refusal;
    3. `SharedPhasePort` isolation across repeated `solve_phase` calls with different `request_id`/`budget_s`/`seed_indices`;
    4. `FrontierCursor` tamper/rebind refusal on every bound component AND bit-for-bit identical candidate sequence/order vs pre-T1 reference fixture;
    5. Fixed-witness certification equivalence (`0` verdict differences on archived witnesses).
- **Gate `G2-T1` — Matched Alternating `A0` A/B Matrix (3 seeds × 2 variants = 6 scored units)**:
  - Variants: `B0` (`install-plan-opt-base` at `2a072a35`) vs `T1` (`install-plan-opt` at `T1-CLIENT-REUSE` clean commit, `dirty == 0`).
  - Alternating execution order on `CPU 10/11`, `ROS_DOMAIN_ID=224`, sequential, no Gazebo:
    `seed0: B0 -> T1`, `seed1: T1 -> B0`, `seed2: B0 -> T1`.
  - **Aggregation & reliability statement**: Finite 3-seed paired AND (`3/3` pairs). Verifies deterministic equivalence and wall-clock speedup on `inputs03` only; does **not** estimate general reliability or capacity. Any incomplete unit sets affected comparisons to `not_evaluated`.
  - **Required observations (all must pass)**:
    1. Capture & process hygiene: `6/6` units `PLAN_READY`, `all_valid == True`, `capture_complete == True`, `replay_possible == True`, exclusive timeline closure `<= 1e-6 s`, raw/stored SHA verification `0` errors, `0` surviving owned native processes.
    2. Zero search/layout drift (`3/3` pairs): selected 8-dim `layout_comparison_key` equal, selected occupied box corners equal (`<= 1e-9 m`), `slots` / `native` / `branches` consumed equal, terminal reason `BRANCHES_CAP`, valid certificate count `>= B0` (exact match expected; any minor timing-induced difference must be audited with zero layout/certificate regression).
    3. Measured performance:
       - Non-native wall time (`wall_s - (connections_native_s + certifications_native_s + local_native_s + ik_native_s)`): **median reduction `>= 40%`** vs paired `B0`, and **`>= 30%`** on each of the 3 seeds.
       - Complete preparation wall time: **median reduction `>= 18%`** vs paired `B0`, and **`T1 < B0`** on all `3/3` seeds.
       - Report `first_certificate_s`, `decode_s`, `semantic_s`, certification `outside_rpc_s`, `placement_frontier`, `compact_placements`, `scheduler_enforce_limit`, and native elapsed times separately without summing overlapping intervals.
    4. Memory bound: `max(peak_RSS_T1) <= max(peak_RSS_B0) + 32 MiB`, session memory cap `2 GiB` unchanged and unbreached.
- **Gate `G3-T1` — Artifacts, Commit, and Closure**:
  - Clean commit on `perf/planning-demand-digests-20261210` in `/tmp/elfin-planning-demand-v2` (no dirty state during scored runs).
  - Write report `/tmp/elfin-planning-demand-v2/docs/status/PLANNING_TRACK1_CLIENT_REUSE_20261210.md`, evidence manifest under `/tmp/elfin-planning-demand-v2/docs/status/evidence/planning_track1_client_reuse/20261210/manifest.json`, and eng role note in primary `docs/agents/eng/` (direct handoff; no mailbox/notify lifecycle required).

---

## 4. Subtask `T2-APERTURE-BRANCH`: Out-of-Container Branch Alignment (Depends on `T1-CLIENT-REUSE`)

### 4.1 WP-2.0 — Mandatory Offline Counterfactual Proof (Before Product Edits)

Before editing `aperture.py`, execute a read-only counterfactual benchmark against the exact frozen scenes and endpoints captured in `seed0/1/2_A0` (from `2a072a35` or `T1` clean `B0`/`T1` archives; **minimum sample rule**: `N >= 100` `edge3` calls and `N >= 30` failed `edge1` calls; if inputs are missing, mark `not_evaluated` and stop):

1. For each unique aperture passage problem `(scene, start, goal, targets=(outside, plane, inside), constraints)` across `seed0/1/2`:
   - Compare baseline `('current-carry', start)`-first triple solving against candidate branch-alignment policies:
     - **Policy P-GoalFirst**: seed `plane -> outside, inside` from `('place-entry', goal)` first, falling back to `('current-carry', start)` and bounded additional seeds.
     - **Policy P-MultiBranchRank**: solve bounded aperture IK triples from `{goal, start}` (and optionally bounded deterministic seed perturbations if IK collapses onto a single branch), then rank complete valid `(outside, plane, inside)` triples by **in-container continuity** first (e.g., `(max_delta(inside, goal), max_delta(outside, plane) + max_delta(plane, inside), L2(inside, goal))`), keeping **every** valid triple in the fallback queue.
     - Optional **P-EdgeOrder** (evaluated separately as a single-factor ablation only if data supports it): solve constrained crossing edges `edge1`/`edge2` (or `edge3`) before `edge0` within a triple while assembling the identical ordered `(edge0, edge1, edge2, edge3)` trajectory.
2. Measure on the **exact same native binaries (`CPU 10/11`)** for BOTH the historical failed cohort AND the historical successful cohort:
   - Full passage wall time: `aperture_ik + edge0 + edge1 + edge2 + edge3` (explicitly charging any `edge0` cost increase when branch reconfiguration moves outside the ULD!).
   - Passage success rate on historical successful cohort (must have **`0` regressions** with fallback intact) and recovery rate on historical failed cohort.
   - Resulting carry path length / nominal timing proxy (ensure out-of-container switching does not create pathological `edge0` detours).
3. **Hard Stop / Pivot Gate (`G1-T2`)**:
   - Proceed to WP-2.1 **only if** the winning counterfactual policy achieves:
     - **`0` lost solutions** on the historical successful cohort (with fallback retained);
     - Net `(aperture_ik + edge0 + edge1 + edge2 + edge3)` wall-time reduction **`>= 25%`** across the cohort (after adding any extra `aperture_ik` and `edge0` time).
   - Otherwise, preserve all counterfactual evidence, commit the diagnostic report, and close `T2-APERTURE-BRANCH` as `blocked` (`outcome: blocked`) rather than pushing an unproved change.

### 4.2 WP-2.1 — Product Implementation (Only After `G1-T2` Passes)

1. Implement the counterfactual-verified policy in `aperture.py` (extracting a small cohesive branch-ranking helper module if `aperture.py` grows beyond a single responsibility):
   - Prioritize branch-aligned `(outside, plane, inside)` triples matching `place_entry` (`goal`) so arm branch changes occur in free space (`edge0`) rather than inside the cramped ULD (`edge3`).
   - Preserve complete ordered fallback across remaining triples/seeds/points/headings.
2. **Explicit Prohibitions**:
   - **NEVER** hard-reject `J3` sign changes or large `max_delta` as infeasible (ranking only; fallback must remain reachable).
   - **NEVER** substitute naive `previous-q` continuous IK (previously disproven: `0/64` failures recovered, `50/67` successes kept).
   - **NEVER** remove or relax `passage_constraints` (`edge1`/`edge2`), `has_plane_witness`, `connection_repair` safety checks, raw joint winding, or final native 6-leg certification.

### 4.3 `T2-APERTURE-BRANCH` Acceptance Gates (Decision-Complete)

- **Gate `G1-T2`**: WP-2.0 offline counterfactual proof passes (`0` successful-cohort regressions, `>= 25%` net `(aperture_ik + edge0..edge3)` reduction, `N >= 100` `edge3` + `N >= 30` failed `edge1`).
- **Gate `G2-T2` — Installed Behavioral Controls (`100%` pass, 0 failures)**:
  - Run `planning_step0_installed_controls.py` + `test_aperture_routing.py`, `test_aperture_guidance.py`, `test_joint_operation_aperture_native.py`, `test_joint_operation_connection.py`, `test_connection_repair.py`, `test_joint_operation_certification.py`, `test_track1_client_reuse_controls.py` bound to `install-plan-opt`.
  - Add and pass behavioral tests (`test_track2_aperture_branch_controls.py`) verifying:
    1. Goal-branch-aligned triple is attempted before mismatched start-branch triple;
    2. Fallback still succeeds when the top-ranked triple fails connection (including a valid large-delta / J3-sign-change fallback path);
    3. Exact shared joint vertices across `start -> outside -> plane -> inside -> goal`, unchanged `passage_constraints` on `edge1`/`edge2`, `has_plane_witness == True`, and raw winding preservation (no `2*pi` wrap).
- **Gate `G3-T2` — Matched Alternating A/B (`T2` vs `T1`, plus Cumulative Report vs `B0/A0`)**:
  - Pre-scoring readiness rehearsal (`<= 120 s`, unscored), then 3 seeds × 2 variants (`T1` frozen install snapshot `install-plan-opt-t1` vs `T2` `install-plan-opt`), alternating `seed0: T1 -> T2`, `seed1: T2 -> T1`, `seed2: T1 -> T2` on `CPU 10/11`, `ROS_DOMAIN_ID=224`, sequential, no Gazebo, `dirty == 0`.
  - **Aggregation & reliability statement**: Finite 3-seed paired AND (`3/3` pairs). Does not estimate general reliability or capacity. Missing units mark affected bars `not_evaluated`.
  - **Required observations**:
    1. Capture & process hygiene: `6/6` `PLAN_READY`, `all_valid == True`, `capture_complete == True`, `replay_possible == True`, closure `<= 1e-6 s`, raw/stored SHA `0` errors, `0` surviving native processes.
    2. **Layout & safety non-regression (`3/3` pairs)**: `T2` selected 8-dim `layout_comparison_key <= T1` (and `<= B0`, lexicographically equal or better — zero layout degradation!), occupied box pose & corners reported, nominal 6-leg duration reported (flag any `> 10%` increase as a defect/risk to analyze), valid certified count reported alongside failed connection counts (never call fewer certifications "redundancy removed" without proof).
    3. **Incremental `T2` vs `T1` performance**:
       - Total native `(aperture_ik + connections)` wall time: **median reduction `>= 25%`** vs paired `T1` (report `edge0`, `edge1`, `edge2`, `edge3`, `align`, `aperture_ik` separately so `edge0` trade-off is transparent).
       - Complete preparation wall time: **`T2 < T1`** on all `3/3` seeds.
    4. **Cumulative `T2` vs `B0/A0` target**:
       - Target: **median complete preparation wall reduction `>= 35%`** vs `B0` (`<= 223.5 s` against `343.883 s` anchor), `3/3` seeds strictly faster, `max(peak_RSS_T2) <= max(peak_RSS_B0) + 32 MiB`, and `first_certificate_s` reported side-by-side.
       - **Honest shortfall rule**: If `T2` passes `G1-T2`, `G2-T2`, layout non-regression, and incremental `T2 < T1`, but cumulative reduction lands `< 35%`, record the exact measured percentage and remaining breakdown honestly (do **not** alter stopping/quotas/budgets to reach `35%`).
- **Gate `G4-T2` — Artifacts, Commit, and Closure**:
  - Clean commit on `perf/planning-demand-digests-20261210` in `/tmp/elfin-planning-demand-v2`.
  - Write report `/tmp/elfin-planning-demand-v2/docs/status/PLANNING_TRACK2_APERTURE_BRANCH_20261210.md`, evidence under `/tmp/elfin-planning-demand-v2/docs/status/evidence/planning_track2_aperture_branch/20261210/manifest.json`, and eng role note in primary `docs/agents/eng/` (direct handoff; no mailbox/notify lifecycle required).

---

## 5. Debug Evidence & Dump Matrix (`.cursor/rules/debug-evidence.mdc`)

| Boundary | T1 trace (every scored run) | Failure trigger | T2/T3 payload (preserved before teardown) | Pre/post window | Format & size budget | Replay / inspection command |
|---|---|---|---|---|---|---|
| Preparation request / response & schedule | Request/input SHA, wall/CPU/RSS, terminal reason, `slots/native/branches`, `first_certificate_s`, selected `layout_comparison_key`, exclusive stage closure | Non-`PLAN_READY`, closure `> 1e-6 s`, layout regression, or `T_opt >= T_base` | `prepare_request.cdr.gz`, `prepare_response.cdr.gz`, `parameters.yaml`, full schedule/timing summary, `memory.jsonl` | Full single-request scope (1 box, `<= 1200 s`) | `.cdr.gz` + JSON, `<= 40 MiB/unit` | `scripts/production/planning_step0_replay.py --inputs ...` + manifest SHA verifier |
| Candidate generation & frozen scene/identity (`T1`) | `decode_s`, `semantic_s`, `hash_s`, `content_hits`, `scene_hits`, `placement_frontier`/`compact_placements` counts & wall, `_fit` counts | Key/digest mismatch, stale-cache hit on mutated scene, candidate order divergence, or `SESSION_RESOURCE_LIMIT` | Failing snapshot `scene_cdr`, mutated vs baseline input pair, cursor state & first divergent candidate index, `memory.jsonl` | Triggered candidate + 1 upstream snapshot / downstream consumer | `.cdr.gz` + JSON, `<= 25 MiB/unit` | `pytest` on `test_track1_client_reuse_controls.py` + `verify_capture.py` |
| Local phase (`PICK`/`PLACE`) (`T1`) | RPC count, wall vs native `elapsed_s`, `valid`/`incomplete` reasons | Wrapper-vs-native mismatch, identity mismatch, or mutation aliasing | `local_phase` request/response `.cdr.gz` + `terminal` JSON | Failing RPC + parent candidate context | `.cdr.gz` + JSON, `<= 30 MiB/unit` | Offline `CheckOperationLocalPhaseV1` replay verifier |
| Aperture IK & global connection (`edge0..3` + repair) (`T1`/`T2`) | Per-edge (`align/edge0/1/2/3`) count, native `elapsed_s`, `success/reason`, `start_goal_max_delta_rad`, `search_checked_states`, `aperture_ik` counts/wall | Lost previously solved passage, `edge0` blow-up, `DEADLINE`/`STATE_CHECK_CAP` spike, or `has_plane_witness` failure | Exact `RefineSnapshotToolTargetV2` & `PlanSnapshotJointPathV2`/`V3` request/response `.cdr.gz`, joint vectors, diagnostics JSON, triple ranking trace | Failing passage + all tried triples for that candidate | `.cdr.gz` + JSON, `<= 100 MiB/unit` | WP-2.0 counterfactual replay script against isolated native nodes |
| Whole-chain certification (`ValidateRouteV2`) (`T1`/`T2`) | `stage_s`, `rpc_s`, `service_s`, `outside_rpc_s`, `leg_sum_s`, `collision_sum_s`, `all_valid`, `certificate_id` | `all_valid != True`, `CERTIFICATION_IDENTITY_MISMATCH`, `PHASE_GEOMETRY_MISMATCH`, or fixed-witness diff | `certification` request/response `.cdr.gz` + `terminal` JSON + phase digest audit | Failing certification + its 3 phase scenes & 6 legs | `.cdr.gz` + JSON, `<= 50 MiB/unit` | Offline `ValidateRouteV2` replay & fixed-witness rechecker |
| Process / install isolation | Pre/post primary `install/` fingerprint, isolated module origin JSON, native binary SHA-256, PID exit audit | Non-isolated import, stray native PID, or dirty worktree during scored run | `isolation_verification.json`, `main_install_delta.json`, `active_process.json`, node logs | Pre-run to post-teardown | `.json` / `.json.gz` / `.log`, `<= 5 MiB/unit` | `verify_isolation.py` + `final_audit.py` |

- **Storage, compression, overhead & retention policy**:
  - Maximum per scored unit: `<= 250 MiB` gzipped; total retained per subtask campaign (6 units + readiness + counterfactual): `<= 2.5 GiB`.
  - Expected T1 boundary capture overhead: `<= 2%` wall (kept identical on both sides of every alternating A/B pair).
  - Retention: **Never** delete, overwrite, or blindly rerun failed attempts; preserve failed attempts under numbered run dirs (`attempt01`, ...) and verify `manifest.json` (`capture_complete == true`, `replay_possible == true`, `raw_sha_errors == 0`) before any teardown.
  - Missing intermediate data is an instrumentation defect: fix capture before spending another scored run.

## User-authorized G1-T1 wire-equivalence amendment (2026-12-10)

G1-T1 item 1 compares exact scene_cdr bytes (length and SHA-256) after deserialization against both original and list paths, and all deserialized request fields with array order and exact floating-point sign preserved. Each array buffer remains independently mutable. Full request CDR byte equality is retired because wire01 demonstrated nondeterministic padding even for repeated unchanged baseline requests. Actual request/response bytes remain captured unchanged and certificate_id remains sha256(raw_request + raw_response). All other gates are unchanged. Preserve wire01 including its original failures and 60 diagnostic samples.

## T1 repair generation 2 (2026-12-11)

Candidate 4ef8dc9c failed G2-T1: all three T1 units hit SESSION_RESOURCE_LIMIT; the first recorded 6,623,982 accounting objects and 1,797,104,064 index bytes. Preserve the complete first campaign at planning_track1_client_reuse/20261210. Replace expanded retained field trees with locally generated compact immutable images; preserve every accounting root and the 2 GiB cap. Before any new scored campaign, require installed behavioral controls plus an offline retained-template memory regression and archived real-scene footprint/field-equivalence proof. Reuse fixed native witness results only after confirming unchanged native binary hashes. Use a new attempt02 evidence directory and new clean revision for the same six paired units and unchanged thresholds. No source or install edits during scoring. T2 remains dependent on complete T1 acceptance.

Generation 2 native identity: the existing build tree installed different native binaries despite no native-source diff. Preserve those artifacts under native_build_mismatch; after each isolated Python build, pin T1's three native nodes to the frozen install-plan-opt-base bytes (the archived A0 hashes). Require equality before launching scored units; the client-only experiment must not compare different native code. This does not modify the baseline installation or native algorithms.

## T1 repair generation 3 (2026-12-11)

Attempt02 has no qualified pair: seed0 B0 lost native processes before callback completion; signal ownership is unknown. Preserve both completed units, interruption records and original audit failure. Missing runtime RSS must not be zero-filled. Before another scored generation, qualify the real runtime-health CLI against healthy, actual-loss and empty controls, and the serial coordinator against synthetic healthy/negative producers proving no next launch on loss. First use a non-scored profile to attribute remaining client costs. The candidate will finish WP-1.3's redundant event work removal with exact candidate-bit/order/work-count controls. Require a new clean revision and installed controls before the same six-unit matrix in a fresh directory; no source/install changes during scoring. All original metric, quota, budget, layout, certification and T2 gates remain unchanged.

## Recorded T1 outcome and post-score correctness repair (2026-12-11)

Attempt03 at 605cfafd completed all six units but failed unchanged G2: non-native median reduction 25.51%, seed0 wall regression, three consumed-native count mismatches and a seed1 certificate-count regression. Preserve the full matrix. Subsequent installed negative controls exposed origin-ULP and signed-zero binding mutations missed by repr/tuple equality; replace the whole binding with exact comparison bytes, and requalify installed controls without claiming new performance acceptance. The 30-call fixed-input B0 IK diagnostic records native branch variation and three failures; it does not amend the gate or authorize T2. No further scored retry is justified solely to seek matching native outcomes. Any native-baseline/evaluation-contract revision needs a separate user ruling.

## WP-1.3 independent continuation (2026-12-11)

Within the original client-only scope, a non-scored complete-input probe established28,285/28,511 bounds-call hits for a128-entry LRU. Add explicit request-owned, fully accounted immutable bounds/digest reuse; retain every parameter bit, work event, cancellation/admission check and existing cap/eviction semantics. Installed behavioral and finite microbenchmark results do not qualify the full performance gate. No threshold, frozen native baseline or T2 prerequisite is revised.
