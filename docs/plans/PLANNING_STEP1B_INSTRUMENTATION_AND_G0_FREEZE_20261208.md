# Planning §11.6 Step 1B: Zero-Behavior-Change Observability Instrumentation and Isolated G0 Freeze Plan

- parent: PLANNING-STEP1-DIAG-20261208
- subtask: ST-1B
- base_revision: 7702260e3c9255bae0e2439c55a45ab36ffcd846
- owner: eng/codex/gpt-6
- status: approved_for_st1b
- dispatch_ready: yes

## 1. ST-1A Disposition and ST-1B Trigger Evidence

`reviews` accepts `ST-1A` (`7702260e`, `docs/status/PLANNING_STEP1_OFFLINE_DIAGNOSTICS_20261208.md`) as complete for its historical archive scope (`7/8` gates passed; zero `src/`/`install/` mutations; `529/529` connections and `131/131` `edge 1` contexts joined; `8/8` behavioral tests passed; deterministic `2/2` SHA match). Thread `2026-12-08_1852_planning-step1-offline-diag.md` (`Q-20261208-1`) has been transitioned to `cancelled` so no further offline rework is spent on historical archives. `eng/codex/gpt-6` MUST run `stop-ack` on that thread to remove `Q-20261208-1` from `OPEN.md`.

`ST-1A` explicitly triggered all four prerequisites for `ST-1B`:

1. **Untimed wall gaps (`380.549 s` / `26.31% > 5%`) and missing CPU attribution**: Notably `candidate_geometry -> placement_frontier` (`165.51 s` across `03/1`, `04/1`, `04/2`), `aperture_ik -> aperture_ik` (`37.06 s` in `03/3`), and the `101.770 s` delta between outer `batched_search` intervals (`777.880 s`) and `SearchSession.backend_s` (`676.109 s`).
2. **Memory-accounting overlap ambiguity**: `accounting_wall_s` (`207.453 s`) lacked per-scan `[t_start, t_end]` timestamps, leaving its overlap with `timing_interval` bounded only to `[39.464, 207.453] s` and with untimed gaps to `[0, 167.990] s`.
3. **Gate 4 causal dependency gap (`879.559 s / 1253.141 s` unattributed post-first time)**: Historical archives recorded only cumulative `cursor.dependencies` rather than the minimal direct `result_ref`s actually consumed by the certified 6-leg trajectory.
4. **G0 not ready (`not_ready`)**: `3` Python modules drifted between `src/` and primary `install/` (`preparation.py`, `placement_coverage.py`, `deploy/hardware_packing_launch.py`), `joint_operation.profile.yaml` did not explicitly pin `operation_placement_policy=priority` (`sim_world.launch` defaults to `legacy`), and no clean freeze build receipt existed.

## 2. Scope and Hard Boundaries

- **Zero planning, search, or safety behavior change**:
  - Do NOT alter candidate generation, placement ranking, geometry admission, `1 mm` collision penetration tolerance, `50000` state-check cap, `eit_star` V2 backend, `direct_check=off`, improvement-window stop policy, `session.pinned` / eviction semantics of cumulative `cursor.dependencies`, or incremental-memory ownership/eviction design.
- **Primary `install/` and `build/` untouched**:
  - Perform all G0 builds strictly in isolated `--build-base build-g0 --install-base install-g0 --log-base log-g0`. Never overwrite or mutate primary `install/` or `build/`.
- **No Gazebo and no scored live simulation**:
  - Verification uses offline unit/behavioral tests, controlled-clock deterministic preparation controls, static SHA/provenance audits, and non-scored launch/parameter resolution checks against `install-g0/`. Make zero live latency, capacity, or reliability claims.
- **Backward-compatible wire shapes**:
  - Preserve exact existing `('timing', ...)` and `('timing_interval', ...)` tuple shapes and existing `certificate_decision` / `cursor.dependencies` fields so existing replay and `ST-1A` analyzers remain compatible; add all new diagnostics additively.

## 3. Technical Scheme (4 Work Packages in ST-1B)

### WP-1B.1: Additive Stage Timing and Thread/Process CPU Instrumentation

- **Target files**:
  - `src/luggage_planning/luggage_planning/joint_operation/preparation_profile.py` (`StageTimings`)
  - `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
  - `src/luggage_planning/luggage_planning/joint_operation/batched_planner.py`
  - `src/luggage_planning/luggage_planning/joint_operation/work_dispatch.py`
- **Design**:
  1. Extend `StageTimings` with injectable `thread_clock=time.thread_time` and `process_clock=time.process_time` (preserving deterministic controlled-clock unit testing) and emit an additive row `('timing_cpu', self.scope, stage, began, ended, max(0., thread_ended - thread_began), max(0., proc_ended - proc_began), outcome, self.unit)` alongside unchanged `('timing', ...)` and `('timing_interval', ...)`.
  2. Wrap the exact untimed boundaries localized in `ST-1A` with independent `timing.call(...)` stages (never lumped into one opaque bucket):
     - In `preparation.py`: `region_classification` (around `region(placement)` / digest lookup in `frontier_groups` and `target_groups`), `frontier_ranking_sort` (`rank_placements`), and `compact_placements`.
     - In `batched_planner.py`: `work_key_compute` (`dispatcher.keys(operation)`), `scheduler_enforce_limit` (`session.enforce_limit()`), `cursor_advance` (`advance(cursor, ...)`), and `work_grant_and_bookkeeping` (grant/defer/enqueue overhead outside `dispatcher.run`).

### WP-1B.2: Exact Memory-Accounting Scan Intervals and Overlap Attribution

- **Target files**:
  - `src/luggage_planning/luggage_planning/joint_operation/search_session.py`
  - `src/luggage_planning/luggage_planning/joint_operation/incremental_memory.py`
- **Design (observability ONLY — zero eviction/cap/ownership changes)**:
  1. Record monotonic `[t_start, t_end]`, `thread_cpu_s`, `process_cpu_s`, `reason`, and enclosing stage/scope for `_measure_memory` / `_fit` scans (either per-scan intervals or bounded per-stage interval records staying strictly within existing trace memory limits) so `accounting_wall_s` reconciles against `timing_interval` with exact overlap (`overlap_min == overlap_max` within `<= 1e-6 s`).
  2. Preserve exact `memory_bytes`, `peak_bytes`, eviction victim order, `SESSION_RESOURCE_LIMIT` triggers, and `accounting` summary compatibility.

### WP-1B.3: Minimal Direct Adopted-Path Dependencies (Solving Gate 4)

- **Target files**:
  - `src/luggage_planning/luggage_planning/joint_operation/joint_candidate_work.py` (`CandidateWorkflow`)
  - `src/luggage_planning/luggage_planning/joint_operation/batched_planner.py` (`retain`)
  - `src/luggage_planning/luggage_planning/joint_operation/search_session.py` (read-only metadata on `CertifiedIncumbent`)
- **Design**:
  1. Track the exact minimal `result_ref`s actually consumed to assemble and certify the adopted 6-leg `plan` (`adopted_direct_dependencies`), tagged by role/leg: chosen `local_pick`, `local_place`, `align` connection, `carry` aperture IK and connection edges, `retreat`/`return` if present, `certification`, and any `atlas` `result_ref` that supplied the seed actually used by the chosen branch.
  2. Explicitly exclude failed, retried, or unadopted aperture/atlas/branch attempts from `adopted_direct_dependencies`, while keeping cumulative `cursor.dependencies` and `session.pinned` completely unchanged so eviction safety is preserved.
  3. Emit `adopted_direct_dependencies` alongside unchanged `dependencies` in `certificate_decision` and trace events so downstream post-first ledgers can prove exact direct path contribution vs shared-work reuse.

### WP-1B.4: Isolated Clean G0 Freeze Build (`install-g0/`) and Resolved Parameter Contract

- **Build command boundary**:
  - Cleanly build `luggage_planning` and its workspace dependencies into `--build-base build-g0 --install-base install-g0 --log-base log-g0` with `-DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DBUILD_TESTING=OFF`. Do NOT touch primary `install/` or `build/`.
- **Explicit G0 parameter freeze contract**:
  - Provide an explicit, reproducible G0 launch/profile configuration contract (without silently breaking legacy/non-G0 callers) pinning every G0 parameter:
    - `operation_search_mode=canonical`
    - `operation_placement_policy=priority`
    - `operation_connection_routing=ordered`
    - `operation_connection_backend=eit_star`
    - `operation_connection_interface=v2`
    - `operation_connection_direct_check=false`
    - `operation_pipeline_mode=reference`
    - `operation_prepare_budget_s=1200.0`
    - `operation_candidate_limit=32`
    - `operation_max_native_candidates=64`
    - `operation_max_branch_attempts=32`
    - `operation_connection_max_edge_s=5.0`
    - `50000` native state-check cap
    - `trajectory_postprocess_backend=ompl_totg`
    - `1 mm` collision penetration tolerance (`collision_penetration_tolerance_m.txt`)
- **Verification receipt**:
  - Emit `g0_freeze_receipt.json` proving `100%` `src/` == `install-g0/` SHA-256 across all audited Python modules, YAML/URDF/SRDF/mesh assets, `collision_penetration_tolerance_m.txt`, and C++ binary provenance (`GNU Build ID` + source SHA manifest), plus non-scored ROS launch/parameter resolution proving resolved parameters match the G0 contract byte-for-byte.

## 4. Decision-Complete Acceptance Criteria (ST-1B)

- **Environment & Interpreter**: `/usr/bin/python3` after `source scripts/setup/env.sh` (and isolated `install-g0/setup.bash` for G0 install checks), conda deactivated; zero Gazebo launches.
- **Exact Verification Commands & Repetitions**:
  1. Existing `luggage_planning` search/session/preparation/coverage/admission pytest suite run against `install-g0/`: `1` full pass, `0` failures.
  2. New behavioral test suite `src/luggage_planning/test/test_step1b_observability_and_direct_deps.py` run **2 consecutive times** against `install-g0/`: `2/2` deterministic passes under controlled clocks.
  3. Deterministic pre-ST-1B vs post-ST-1B A/B equivalence check on frozen deterministic preparation fixture(s) (`2` runs each): `100%` identical outputs.
  4. `ST-1A` regression check: `/usr/bin/python3 -m pytest docs/status/evidence/planning_step1_diag/20261208/test_step1_offline_diag.py` (`8/8` pass).
  5. Isolated G0 freeze build & audit script producing `g0_freeze_receipt.json` and pre/post primary `install/` SHA verification (`0` changed files).
- **Mandatory Pass Gates (all 8 MUST pass)**:
  1. **Behavior equivalence**: On frozen deterministic preparation controls (covering cancellation, deadline, quota/eviction, and multi-incumbent replacement), candidate order, rejection scopes, native call sequence, incumbent scores, final pose, and plan digest are `100%` identical before vs after ST-1B.
  2. **Wall + CPU closure**: On controlled preparation trace(s) under `install-g0/`, `|(sum(exclusive_stage_s) + sum(untimed_gap_s)) - whole_preparation_s| <= 1e-6 s`, untimed gap ratio is `<= 5%` of `whole_preparation_s`, and every timed stage emits finite non-negative `thread_cpu_s` and `process_cpu_s`.
  3. **Exact accounting overlap**: Accounting scan intervals reconcile against `accounting_wall_s` within `<= 1e-6 s` with exact `timing_interval` overlap (`overlap_min == overlap_max` within `<= 1e-6 s`).
  4. **Direct adopted dependencies (Gate 4 closure)**: Every `certificate_decision` emits `adopted_direct_dependencies` separate from cumulative `cursor.dependencies`; behavioral tests prove failed/unused aperture & atlas branches are excluded, shared adopted witnesses are included once, and `session.pinned` / eviction safety is unchanged.
  5. **Wire backward compatibility**: Existing `('timing', ...)` / `('timing_interval', ...)` schemas and `ST-1A` `test_step1_offline_diag.py` (`8/8`) pass without regression.
  6. **Isolated G0 freeze & zero drift**: Clean `install-g0/` build (`exit_code == 0`), `0` `src/` vs `install-g0/` drifts (`298/298` Python + `20/20` assets + `1 mm` policy + `6/6` C++ binaries with Build ID & source manifest), and `100%` resolved G0 parameter contract match.
  7. **Primary install & sim untouched**: Pre/post SHA-256 inventory of primary `install/` shows `0` modified files; `0` Gazebo launches; zero live speed/reliability claims.
  8. **Bounded instrumentation overhead**: Measured wall overhead of new instrumentation on controlled deterministic benchmark is explicitly reported and `<= 5%` (heavy T3 profiling stays off by default).
- **Revision / Dirty-State Rule**: Passing Result MUST cite a real Git commit on `master` committing ONLY ST-1B-owned source/test/config files, `docs/status/PLANNING_STEP1B_OBSERVABILITY_G0_20261208.md`, and the `eng` role note, with primary `install/` untouched.

## 5. Evidence Requirements and Dump Matrix

Per `.cursor/rules/debug-evidence.mdc`, preserve replayable boundary artifacts under `docs/status/evidence/planning_step1b/20261208/` (`<= 50 MiB` total; do NOT delete prior evidence):

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Pre/post window | Format and size budget | Replay/inspection command |
|---|---|---|---|---|---|---|
| `observability_equivalence` | Pre vs post candidate count, call sequence digest, incumbent score vector, plan digest, overhead `%` | Any candidate/score/plan divergence or overhead `> 5%` | Diff of pre/post candidate sequence, native call args, trace events | `+-10` events around first divergent call | JSON, `<= 10 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1b/20261208/verify_step1b.py --inspect-equiv` |
| `accounting_interval_overlap` | `whole_s`, `exclusive_s`, `untimed_gap_pct`, `accounting_s`, `overlap_min/max`, `thread_cpu_s`, `process_cpu_s` | Closure delta `> 1e-6 s`, `untimed_gap_pct > 5%`, or `overlap_min != overlap_max` | Sorted interval stack, accounting scan records, offending gap slice | `+-10` events around offending slice | JSON, `<= 15 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1b/20261208/verify_step1b.py --inspect-timing` |
| `direct_dependency_trace` | Adopted `certificate_id`, `adopted_direct_dependencies`, cumulative `dependencies`, excluded failed refs, `pinned` count | Failed/unused ref leaks into direct deps, missing consumed leg ref, or eviction regression | Full candidate workflow trace, `certificate_decision`, `session.pinned` snapshot | Candidate cursor start to `retain` `+5` events | JSON, `<= 10 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1b/20261208/verify_step1b.py --inspect-deps` |
| `g0_isolated_freeze` | `install-g0` build exit code, drifted file count (`0`), Build IDs, resolved G0 param diff (`0`), primary `install/` changed count (`0`) | Any `src/` vs `install-g0/` drift, param mismatch, or primary `install/` mutation | Full per-file SHA diff, colcon build log tail, resolved launch param dump | Static build & launch resolution snapshot (`+-0`) | JSON + log, `<= 15 MiB` | `/usr/bin/python3 docs/status/evidence/planning_step1b/20261208/verify_step1b.py --inspect-g0` |

- **Capture-Health Gate**: `manifest.json` MUST record tested Git commit, dirty-file count, command list, artifact sizes, missing items, `capture_complete: true`, and `replay_possible: true`.
- **Required Deliverables**:
  - Report: `docs/status/PLANNING_STEP1B_OBSERVABILITY_G0_20261208.md`
  - Evidence bundle: `docs/status/evidence/planning_step1b/20261208/` (`manifest.json`, `verify_step1b.py`, `equivalence_ab.json`, `timing_cpu_closure.json`, `direct_deps_verification.json`, `g0_freeze_receipt.json`, `primary_install_unchanged.json`)
  - Eng role note (`docs/agents/eng/...`), `stop-ack` on `ST-1A` (`2026-12-08_1852_planning-step1-offline-diag.md`), and `scripts/agent_complete.sh` closing `ST-1B`.

## 6. Subtask Status Table

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Status / Dispatch |
|---|---|---|---|---|---|---|---|
| `ST-1A` | `codex/gpt-6` | `none` | `4ce09a0134d0db257417a8b2546dfeec53b63cda` | WP-1..WP-4 read-only historical archive diagnostics | 7/8 gates passed at `7702260e`; Gate 4 archive limit transferred to `ST-1B` | `run_step1_offline_diag.py` (2/2) + `pytest` (8/8) | `cancelled` (accepted by reviews; awaiting owner `stop-ack`) |
| `ST-1B` | `codex/gpt-6` | `none` (mailbox; `ST-1A` accepted at `7702260e`) | `7702260e3c9255bae0e2439c55a45ab36ffcd846` | WP-1B.1..WP-1B.4 zero-behavior-change observability instrumentation + isolated `install-g0/` freeze | All 8 gates in §4 pass; primary `install/` untouched; zero Gazebo runs | `install-g0/` regression + `test_step1b_observability_and_direct_deps.py` (2/2) + A/B equivalence + `ST-1A` `8/8` | `dispatch_ready: yes` |
