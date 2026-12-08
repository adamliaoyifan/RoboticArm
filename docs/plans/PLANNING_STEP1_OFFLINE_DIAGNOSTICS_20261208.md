# Planning §11.6 Step 1: Offline Diagnostics Plan, Design, and Acceptance

- parent: PLANNING-STEP1-DIAG-20261208
- base_revision: 9be4e0de62b4389d0168610169bee632b3d9aa0e
- owner: eng/codex/gpt-6
- status: approved_for_st1a
- dispatch_ready: yes (ST-1A); no (ST-1B)

## 1. Scope and Hard Boundaries

This plan defines the executable work packages, frozen inputs, evidence layout, and decision-complete acceptance criteria for **§11.6 Step 1 (Offline Diagnostics)** of `docs/status/PLANNING_SYSTEM_50X_REVIEW_20261208.md`, covering:

- **§11.1**: Exclusive wall-time attribution and timeline closure of the `563.063 s` arithmetic residual (`1446.626 s` total − `676.109 s` `SearchSession.backend_s` − `207.453 s` `accounting_wall_s`).
- **§11.4**: Exclusive post-first-certificate ledger (`1253.141 s` / `86.625%` of total preparation wall clock) preserving the existing improvement window.
- **§7 G0**: Source-versus-install drift inventory and launch/profile freeze-readiness audit.
- **§12**: Read-only `edge 1` upstream context join (`131` calls: `64` `STATE_CHECK_CAP` + `67` success).

### Hard Boundaries

- **ST-1A is strictly offline and read-only on product behavior**:
  - Zero edits under `src/`.
  - Zero mutations to `install/`.
  - Zero Gazebo or simulation runs.
  - Zero new native solver or IK calls.
  - Zero live latency, capacity, or reliability claims.
  - No modification of improvement-window stop policies and no incremental-memory redesign or implementation.
- **ST-1B (`depends_on: ST-1A`, `dispatch_ready: no`)** is explicitly reserved as a gated follow-on subtask and MUST NOT run until `reviews` inspects ST-1A findings. ST-1B is triggered only if ST-1A reveals `> 5%` unattributed untimed wall gaps or missing thread/process CPU attribution that require lightweight zero-behavior-change instrumentation and/or an isolated G0 clean freeze build rehearsal.

## 2. Frozen Input Matrix and Environment

- **Interpreter**: `/usr/bin/python3` (ROS Humble Python 3.10) after `source scripts/setup/env.sh`, with conda environments deactivated.
- **Five Frozen Archived `prepare_trace` Workloads** (all 5 required; missing files MUST be marked `not_evaluated` and MUST NOT be synthesized or skipped silently):

| Case ID | Run | `prepare_trace` Path | Recorded `whole_s` |
|---|---|---|---:|
| `03/1` | `three_box_lidar_cpp_03` | `docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_03/driver/prepare_trace.json` | `272.947 s` |
| `03/2` | `three_box_lidar_cpp_03` | `docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_03/driver/prepare_trace_observed-1796691542134264105.json` | `86.279 s` |
| `03/3` | `three_box_lidar_cpp_03` | `docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_03/driver/prepare_trace_observed-1796691813529888067.json` | `638.725 s` |
| `04/1` | `three_box_lidar_cpp_04` | `docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_04/driver/prepare_trace.json` | `203.691 s` |
| `04/2` | `three_box_lidar_cpp_04` | `docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_04/driver/prepare_trace_observed-1796710727710916150.json` | `244.984 s` |

- **Companion Frozen Inputs**:
  - Run manifests and resolved launch configs for `three_box_lidar_cpp_03` and `three_box_lidar_cpp_04` under `docs/status/evidence/five_box_mixed_closed_loop/20261208/`.
  - `docs/status/evidence/planning_system_review/20261208/baseline_metrics.json`
  - `docs/status/evidence/planning_system_review/20261208/supplement_metrics.json`
  - `docs/status/evidence/planning_system_review/20261208/connection_input_audit.json`
  - `docs/status/evidence/planning_system_review/20261208/edge1_joint_delta.json`
  - `docs/status/evidence/corner_search_audit/20261208/connections.json`
  - Active workspace `src/` vs `install/` paths resolved under `scripts/production/run.sh`.
- **Instance-Key Rule (§11.5)**: Never key connection or trace joins solely on `request_id` (529 connection records share 460 unique `request_id` values). Always key every join by `(run, prepare_id, occurrence_index, raw_sha256)`.

## 3. Technical Scheme (4 Offline Work Packages in ST-1A)

### WP-1: Exact Interval-Union Timeline & Exclusive Wall-Time Closure (563.063 s Residual)

1. Parse all `timing_interval` events (`[stage, substage, t_start, t_end, status, label]`) and timestamped trace events (`work_*`, `resource_accounting`, `incumbent`, `search_finished`, `carry_postprocess`, `map_finalization`, `position_visit`, `position_visit_finished`, `placement_frontier_progress`, etc.) across all 5 `prepare_trace` files.
2. Perform sweep-line / interval-stack decomposition over `[t_whole_start, t_whole_end]` (`root/whole_preparation`) so that every elementary time slice `[t_i, t_{i+1}]` is owned exclusively by its innermost active `timing_interval` (breaking ties deterministically by shorter duration, then deepest stack depth, then lexical `(stage, substage)`). Record **both** `inclusive_s` and `exclusive_s` per `(stage, substage)` with zero double counting.
3. Verify exact additive closure per case and across the `1446.626 s` aggregate:
   - `|(sum(exclusive_stage_s) + sum(untimed_gap_s)) - whole_preparation_s| <= 1e-6 s`.
   - Assert zero negative-duration intervals or out-of-bounds slices.
4. Cross-reconcile:
   - `SearchSession.backend_s` (`676.109 s`) vs `timing_interval` backend spans vs native `elapsed_s` across the 529 connection records matched by `(run, prepare_id, occurrence_index, raw_sha256)` to separate client-side adaptation, serialization, and RPC wait from native compute.
   - `accounting_wall_s` (`207.453 s`) overlap with active `timing_interval` spans (e.g., accounting executed inside `batched_search/candidate_intern` versus inside untimed gaps).
5. Extract every untimed gap `> 0.05 s` belonging to `whole_preparation \ union(inner timing_intervals)`. For the top gaps covering `>= 95%` of total untimed gap time per case, emit `(t_start, t_end, dt_s, prev_interval, next_interval, intervening_event_counts_and_tags, mapped_source_file:line)` by locating the enclosing Python/C++ call sites in `src/luggage_planning/`.
6. Explicitly record `instrumentation_gaps` for anything unobservable from archived traces (e.g., thread-vs-process CPU split inside untimed gaps or Python-vs-C-extension breakdown) to inform whether ST-1B is needed.

### WP-2: §11.4 Post-First-Certificate Exclusive Ledger (1253.141 s / 86.625%)

1. Reconstruct `first_incumbent`, every incumbent replacement (timestamp, full score vector, pose/orientation in container frame, physical deltas in `m` / `rad` / `s`, explicitly flagging numerical noise `< 1e-9 m`), and `final_selected` for each of the 5 cases.
2. Partition exclusive `post_first_s` (`[t_first_cert, t_search_finished]`, with post-search tail `carry_postprocess` / `map_finalization` tabulated separately so closure against `post_first_s` remains exact) into mutually exclusive additive buckets summing to `post_first_s` within `<= 1e-6 s`:
   - `improved_layout_chain`
   - `same_layout_motion_improvement`
   - `equal_score_or_unadopted_certificates`
   - `higher_ranked_unfinished` (split by exact stop reason: `STATE_CHECK_CAP`, `DEADLINE`, `ALLOWANCE`/`QUOTA`, `CANCELLED`, etc.; NEVER labeled infeasible)
   - `explicit_proved_rejections` (split by proved rejection scope)
   - `unattributed_or_scheduler_gap`
3. Count shared work (shared IK, shared scenes, shared connection witnesses) **exactly once** in the cost ledger, and emit a separate `reverse_dependency_credits` table linking unadopted or intermediate work that directly fed later adopted certificates.

### WP-3: G0 Identity, Source-vs-Install Drift & Launch/Profile Freeze Audit

1. Record exact workspace `HEAD`, dirty file count and paths, and SHA-256 checksums for URDF, SRDF, meshes, tool geometry, `1 mm` collision-policy config, `joint_operation.profile.yaml`, and launch YAML files.
2. Under `source scripts/setup/env.sh` and `scripts/production/run.sh` import/runtime resolution, compare `100%` of active `luggage_planning` Python modules (`src/` vs `install/`), compiled C++ node binaries (`snapshot_joint_path_node`, `grasp_local_check_node`, `trajectory_postprocess_worker`, etc., recording installed binary SHA-256, build/source mtime, and git provenance), and profile/launch YAML files.
3. Verify the resolved G0 parameter contract (`canonical`, `priority` placement, ordered aperture, `eit_star` V2, `direct_check=off`, `reference` pipeline, `1200 s` / `32/64/32` / `5 s` / `50000` check cap, approved `shortcut+TOTG` postprocessing, `1 mm` collision policy) against launch defaults and list exact prerequisites/blockers for a clean G0 freeze in ST-1B.

### WP-4: §12 Read-Only `edge 1` Upstream Context Join

1. Join all `131` `edge 1` calls (`64` `STATE_CHECK_CAP` + `67` success, keyed by `(run, prepare_id, occurrence_index, raw_sha256)`) back to their `prepare_trace` `aperture_ik` (`plane` / `outside` / `inside`), `aperture_region`, and placement/`post_first` bucket records without running any solver.
2. Export per-call `(centre_joints, outside_joints, outside_n, seed_name, aperture_ik_reason, max_joint_delta_rad, j3_sign_flip, post_first_bucket)` so the later §12 incremental normal-direction IK probe has ready-to-use frozen fixtures.

## 4. Decision-Complete Acceptance Criteria (ST-1A)

- **Exact Execution Commands**:
  1. `source scripts/setup/env.sh && /usr/bin/python3 docs/status/evidence/planning_step1_diag/20261208/run_step1_offline_diag.py --out docs/status/evidence/planning_step1_diag/20261208/`
  2. `source scripts/setup/env.sh && /usr/bin/python3 -m pytest docs/status/evidence/planning_step1_diag/20261208/test_step1_offline_diag.py`
- **Repetitions and Aggregation**:
  - Execute `run_step1_offline_diag.py` twice consecutively (`run1`, `run2`) on the exact frozen inputs and verify `sha256(normalized_run1) == sha256(normalized_run2)` (`2/2` pass; deterministic offline recomputation — explicitly declares zero live reliability or speedup claim).
- **Mandatory Pass Gates (all 8 MUST pass)**:
  1. **Input integrity**: `5/5` `prepare_trace` SHA-256 and `529/529` connection SHA-256 verified; `unique_connection_instances == 529` (`0` overwrites).
  2. **Wall-time closure**: `|(sum(exclusive_stage_s) + sum(untimed_gap_s)) - whole_preparation_s| <= 1e-6 s` per case and aggregate (`1446.626 s`); `0` negative spans.
  3. **Residual gap attribution**: every untimed gap `> 0.05 s` emitted; top gaps covering `>= 95%` of total untimed gap time per case mapped to `(prev_interval, next_interval, intervening_events, source_file:line)`; `accounting_wall_s` (`207.453 s`) overlap bounded and reconciled.
  4. **Post-first closure**: exclusive `post_first_s` categories sum to `post_first_s` within `<= 1e-6 s` per case and aggregate (`1253.141 s`); every incumbent replacement carries its full score vector and physical deltas; shared work is counted once with a separate reverse-dependency ledger; `0` unfinished candidates labeled infeasible.
  5. **G0 drift inventory**: `100%` of audited `luggage_planning` Python modules, C++ binaries, profile/launch YAMLs, and URDF/SRDF/collision-policy configs recorded with `(src_sha256, install_sha256, match_bool)` and resolved-parameter diff.
  6. **Edge1 upstream join**: `131/131` `edge 1` calls joined (or exact unjoinable count plus explicit root cause; never silently dropped).
  7. **Zero unintended side effects**: `git diff --stat -- src/ install/` empty; `0` Gazebo/sim launches; `0` product code or install mutations.
  8. **Behavioral unit tests**: `>= 4` focused behavioral pytest tests pass on synthetic traces covering: (a) nested interval exclusivity (zero double counting), (b) untimed gap boundary extraction, (c) reused `request_id` non-overwrite preservation, and (d) shared-work single-counting plus reverse-dependency credits.
- **Revision / Dirty-State Rule**: Passing Result MUST cite a real Git commit on `master` committing `docs/status/PLANNING_STEP1_OFFLINE_DIAGNOSTICS_20261208.md` and the `eng` role note, with `src/` and `install/` clean and untouched.

## 5. Evidence Requirements and Dump Matrix

Per `.cursor/rules/debug-evidence.mdc`, failure or inconsistency in any offline diagnostic boundary MUST preserve durable replayable artifacts before retrying.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Pre/post window | Format and size budget | Replay/inspection command |
|---|---|---|---|---|---|---|
| `prepare_trace_timeline` | Case ID, SHA-256, `whole_s`, `exclusive_s`, `untimed_gap_s`, closure delta | Closure delta `> 1e-6 s`, negative span, or missing/corrupt trace SHA | Failing case sorted interval stack, offending slice `[t_i, t_{i+1}]`, raw neighboring events | `+-10` events around offending slice | JSON, `<= 15 MiB` total | `/usr/bin/python3 docs/status/evidence/planning_step1_diag/20261208/run_step1_offline_diag.py --inspect-timeline <case>` |
| `post_first_ledger` | Case ID, `first_s`, `post_first_s`, bucket sums, replacement count, shared-work count | Bucket sum delta `> 1e-6 s`, double-counted shared item, or `unfinished` labeled infeasible | Full incumbent history, offending `work_*`/`shared_*` event chain, reverse-dependency edges | From `first_incumbent` `-5` events to `search_finished` `+5` events | JSON, `<= 15 MiB` total | `/usr/bin/python3 docs/status/evidence/planning_step1_diag/20261208/run_step1_offline_diag.py --inspect-post-first <case>` |
| `g0_install_drift` | Audited item count, matched/drifted counts, resolved profile flags | Unreadable binary/module path, ambiguous import origin, or unresolved launch parameter | Full per-file `(src_path, install_path, src_sha256, install_sha256, import_origin)` diff record | Single static snapshot (`+-0`) | JSON, `<= 5 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1_diag/20261208/run_step1_offline_diag.py --inspect-g0` |
| `edge1_upstream_join` | Total `edge 1` count (`131`), joined count, unjoinable count, J3 flip split | `joined + explicit_unjoinable != 131`, SHA mismatch, or `request_id` collision overwrite | Unjoinable connection row, candidate `(run, prepare_id, occurrence_index, raw_sha256)` tuple, nearby `aperture_*` trace window | `+-20` `prepare_trace` events around request tag | JSON, `<= 10 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1_diag/20261208/run_step1_offline_diag.py --inspect-edge1` |

- **Total Evidence Budget & Retention**: `<= 50 MiB` total under `docs/status/evidence/planning_step1_diag/20261208/` (JSON + Python script/tests, LF line endings; do NOT delete or overwrite prior `docs/status/evidence/` directories).
- **Capture-Health Gate**: `manifest.json` MUST record tested Git commit, dirty-file count, input SHA-256s, artifact sizes, missing items, `capture_complete: true`, and `replay_possible: true`.
- **Required Deliverables**:
  - Report: `docs/status/PLANNING_STEP1_OFFLINE_DIAGNOSTICS_20261208.md`
  - Evidence bundle: `docs/status/evidence/planning_step1_diag/20261208/` (`manifest.json`, `run_step1_offline_diag.py`, `test_step1_offline_diag.py`, `timeline_closure.json`, `untimed_gaps.json`, `post_first_ledger.json`, `g0_identity_audit.json`, `edge1_upstream_join.json`, `determinism_check.json`)
  - Eng role note (`docs/agents/eng/...`) and mailbox closure via `scripts/agent_complete.sh`.

## 6. Subtask Breakdown

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Dispatch ready |
|---|---|---|---|---|---|---|---|
| `ST-1A` | `codex/gpt-6` | `none` | `9be4e0de62b4389d0168610169bee632b3d9aa0e` | WP-1..WP-4 read-only offline diagnostics on 5 frozen traces + 529 connections + `src/`/`install/` identity | All 8 gates in §4 pass; deterministic 2/2 runs; zero `src/`/`install/` changes; report + bundle + committed role note | `run_step1_offline_diag.py` (2 runs) + `pytest test_step1_offline_diag.py` (`>= 4` behavioral tests) | `yes` |
| `ST-1B` | `codex/gpt-6` | `ST-1A` | `TBD (after ST-1A)` | Gated follow-on: lightweight zero-behavior-change instrumentation for `>5%` untimed/CPU gaps and/or isolated G0 clean freeze build | Triggered and disambiguated only after `reviews` reviews ST-1A findings | `TBD upon ST-1A review` | `no` |
