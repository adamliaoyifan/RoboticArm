# Planning Wave A Optimization Plan: Certified 8-Dim Layout Tie Pruning (No Atlas)

- Parent lineage: `PLANNING-NO-ATLAS-OPT-20261210` → **Wave A (`WAVE-A-LAYOUT-TIE-PRUNING`)**
- Worktree & branch: `/tmp/elfin-planning-demand-v2` on `perf/planning-demand-digests-20261210`
- Base revision: `2480ba4c985c36fc3d5eea8548c8cf8e3b62735e` (includes Track 1 WP-1.1..WP-1.4 + `frontier_inputs.py`, 264/264 installed controls passing; untouched `2a072a35` baseline install frozen at `install-plan-opt-base`)
- Execution owner: `eng` / `codex` / `gpt-6-astra` (**Astra high**), direct handoff (no `agent_notify` / `OPEN.md` mailbox lifecycle)
- Next deferred wave (out of scope here): **Wave B** (`SnapshotToolIK` cold-cache budget & deterministic KDL multi-branch selection + Track 2 `aperture.py` out-of-container branch alignment)

## 1. User Ruling & Measured Problem Statement

1. **Track 1 (`2480ba4c`) disposition (user-approved)**:
   - Track 1's clean client optimizations (`array('B')` CDR transport, request-owned compact immutable scene images, read-only ACM fixed-point check, `SharedPhasePort` template isolation, `frontier_inputs.py`, `-300 MiB` RSS, `264/264` installed controls) are **retained as the base** for Wave A.
   - Do **not** spend additional scored runs trying to clear the old `G2-T1` single-seed `B0`-vs-`T1` bar on client caches alone: `native_ik_repeat01` proved `SnapshotToolIK` itself is non-deterministic across identical requests (`0.313 s` cold scene-build exceeding `0.2 s` budget + unseeded KDL restarts jumping up to `6.277 rad` across 4 arm branches). That native IK defect is explicitly deferred to **Wave B**.
2. **Measured Wave A bottleneck (archived `2a072a35` `seed0/1/2_A0`)**:
   - All three `A0` runs find their final winning 8-dim `PriorityRanking` corner (`[False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16]`) at `cert#07` (`65.4 s / 77.1 s / 63.8 s`), yet continue running to `318.6 s / 343.9 s / 359.8 s` (`BRANCHES_CAP = 32`).
   - Across `cert#07..#28/#29/#32`: **`22/22` (`seed0`), `23/23` (`seed1`), and `26/26` (`seed2`)** certifications have the **exact, bit-for-bit identical 8-dim layout score** (`0` strictly better, `0` strictly worse). **77.6%–82.3% (`253–296 s`)** of total preparation wall time is spent re-solving and re-certifying exact 8-dim layout ties on an already-certified corner pose!
   - Root cause in source:
     - `position_batches.py:164-182` (`next_batch`) appends new grasp alternatives onto an already-certified `PositionOptions` (`position.key`) and re-enqueues it into `batch[key]` whenever `row_score == incumbent[:8]`.
     - `batched_planner.py:333` only skips `position.score > incumbent[:len(position.score)]` (strict `>`), letting `==` ties enter `run_position`.
     - `batched_planner.py:108-112, 280`: `certified_positions` tracks `candidate_id` instead of certified layout/position state, and when a tie certificate is rejected by duration at `L108`, `certified_positions.add` never executes, so `run_position_work()` immediately spins into alternative `#2..#22` on that same position.

## 2. Hard Invariants & Non-Negotiable Constraints

1. **NEVER touch partial-prefix dominance (`strictly_dominated_prefix`)**:
   - `optimistic_score` (`preparation.py:640`) is ONLY a 2-element prefix `(upper, depth_cell)`. Partial prefixes (`len < full_layout_width`, i.e., `< 8` in `priority` mode) **MUST remain strictly `>`**! Two candidates with the same `(upper, depth_cell)` at different `(x, y)` can differ on dimensions 3–8 (e.g., `not_corner=False` vs `True`, smaller `gap_excess_m`, fewer `unusable_cells`).
   - Exact-tie pruning (`>=`) is permitted **ONLY** when:
     1. A **complete, native 6-leg certified incumbent** already exists (`session._live() and session.incumbent is not None`);
     2. `priority` mode is active AND `not adjacent_depth_regions` (preserving `CertifiedLayoutSelection` area-tolerance semantics when `adjacent_depth_regions=True`);
     3. The candidate/position has a **complete finite layout vector** of exact full layout width (`len(score) == len(incumbent.layout_score) - 2`, i.e. all 8 `PriorityRanking.FIELDS` dimensions, excluding `(nominal_duration_ns, candidate_id)`);
     4. `score >= incumbent_layout` (`incumbent.layout_score[:len(score)]`).
2. **Explicit opt-in configuration & clean auditability**:
   - Gate the behavior behind an explicit typed configuration/parameter flag (e.g., `prune_certified_layout_ties: bool = False` in `SearchConfiguration` / `prepare_node.py` / `planning_step0_replay.py --prune-certified-layout-ties`, keeping legacy default `False` until accepted so single-factor `OFF` vs `ON` comparison works on identical code!).
   - Every tie-pruned candidate/position MUST emit a structured trace event (e.g., `position_layout_tie_pruned` with `scope='certified_layout_tie_not_infeasibility'`) and MUST NEVER be mislabeled as geometric infeasibility, collision, or `BIN_FULL`.
3. **Unchanged safety, quotas, environment, and isolation**:
   - **Atlas OFF** (`A0` resolver, no `install-step0-resources` overlay).
   - **Archived `2.01 m` `inputs03`** (`41ef98f7430e0035ce23edb7508292504aa5a3c241f0026091ea003b24f9f248`, `--case 0`). Never mix with `2.117 m` deploy scenes.
   - **Zero changes to**: `ValidateRouteV2` 6-leg `10 ms` native certification, `PENETRATION_TOLERANCE_M`, `has_plane_witness`, `1200 s` request budget, `32/64/32` quotas, improvement window formula, `2 GiB` session memory cap, `event` memory mode, EIT* V2, `ordered`, `direct off`, `reference`, `priority`.
   - **Zero changes to C++ native binaries in Wave A**: pin unchanged `B0` native binaries in `install-plan-opt` as established in Track 1 (`native_pin`), verify 0 native binary diff against `install-plan-opt-base`.
   - **Zero writes to primary `/home/adamliao/work/elfin_humble_ws/install/`, zero Gazebo runs, zero production default promotion.** System `/usr/bin/python3` after `source scripts/setup/env.sh`.
   - Build strictly inside `/tmp/elfin-planning-demand-v2`:
     ```bash
     source scripts/setup/env.sh
     source /home/adamliao/work/elfin_humble_ws/install/setup.bash
     colcon --log-base log-plan-opt build \
       --build-base build-plan-opt \
       --install-base install-plan-opt \
       --packages-select luggage_planning \
       --executor sequential \
       --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
     ```

## 3. Bounded Implementation Scope (WP-A.1 .. WP-A.3)

1. **WP-A.1 — Complete-layout exact-tie pruning in `PositionBatchSource` and `BatchedSearchPlanner`**:
   - Add explicit helper predicate (e.g., `dominated_or_tied_layout(score, incumbent_layout)` in `layout_bounds.py` with explicit full-width & finiteness checks — never accepting partial prefixes!).
   - **`position_batches.py`**:
     - In `PositionBatchSource.next_batch()` (after `row_score = tuple(self.score(row))` at `L164`), when `prune_certified_layout_ties` is enabled and `dominated_or_tied_layout(row_score, incumbent_layout)` holds: emit `position_layout_tie_pruned` (`stage='batch_enqueue'`), do NOT append to `position.alternatives` and do NOT enqueue/re-enqueue `position` into `batch[key]`.
     - Also clean any already-pending `position` in `self.pending` whose `position.score` has become `>= incumbent_layout` once an incumbent is adopted, so stale pending ties are dropped before `layout_order` / `select_positions`.
   - **`batched_planner.py`**:
     - At `L333` (batch dispatch / deferred resume): when `prune_certified_layout_ties` is enabled and `dominated_or_tied_layout(position.score, incumbent_layout)` holds, drop from `deferred`, emit `position_layout_tie_pruned` (`stage='position_dispatch'`), release any unfinished cursors cleanly (`session.release(...)`), and `continue`.
     - Inside `run_position_work()` (`L185-281`): check before `new_cursor` / cursor restart AND right after `advance(cursor, ...)` (when `retain()` may have adopted a certificate!): if `dominated_or_tied_layout(position.score, incumbent_layout)` now holds (including when this very position just became certified with equal-or-better score, OR when a valid tie certificate was returned and not adopted at `L108`), emit `position_layout_tie_pruned` (`stage='position_visit'`) and **break out immediately**, releasing unfinished cursors cleanly without leaking `session.pinned` or accounting roots.
     - Also ensure `priority_search_result` (`L349-354`) accurately classifies tie-pruned positions (not falsely claiming `better_than_incumbent=True` or `container_full=True`).
2. **WP-A.2 — Pre-admission exact-tie short-circuit & producer exhaustion audit**:
   - First run a **non-scored diagnostic run** on `seed0` (`inputs03` case 0) with WP-A.1 enabled to measure:
     1. Exact post-`#7` tie certifications (target: `0`);
     2. Exact remaining wall time spent in `source.next_batch()` / `raw_candidates()` (`contact_proposal`, `contact_quality`, `compact_placements`, `placement_frontier`) after `#7` wins until `source.exhausted` / termination!
   - **Data-driven rule (measure before adding complexity)**:
     - If WP-A.1 alone already exhausts cleanly with low producer tail (e.g., total wall already `<= 120 s` and producer tail after `#7` `<= 25 s`), keep the diff minimal and do NOT over-complicate `preparation.py`.
     - If the diagnostic proves `preparation.py` spends `> 25 s` after `#7` calling `bound_placement_admission` / `contact_quality` / `compact_placements` on candidates that can ONLY produce `>= incumbent_layout`, add **exact, mathematically sound** pre-admission full-8d tie pruning in `preparation.py:admitted_candidates()` (ONLY on complete 8-dim score, NEVER on 2-dim partial prefix, NEVER dropping any strictly-better `<` candidate!), and re-verify on the diagnostic before entering scoring.
3. **WP-A.3 — Exact trade-off transparency**:
   - Wave A intentionally stops tie-breaking on `nominal_duration_ns` among plans that share the **exact same 8-dim `PriorityRanking` layout vector** once a valid native 6-leg certificate exists at that 8-dim layout score.
   - Strictly better (`<`) 8-dim layouts remain 100% eligible across all layers, regions, frontiers, continuations, and compact snaps.

## 4. Decision-Complete Acceptance Gates

### Pre-scoring Rehearsal (Unscored, bounded `<= 120 s` wall)
- Run `readiness01` on `install-plan-opt` (with `taskset -c 10,11` at process creation, pinned `B0` native binaries verified via SHA-256 preflight, all imported `luggage_planning.*` verified inside `install-plan-opt`, all 3 owned native nodes cleanly exited). Pre-first-unit startup failures consume no seed and are logged separately.

### Gate `G1-WA` — Installed Behavioral Controls (`100%` pass, 0 failures, behavioral only)
1. Run full relevant installed suite bound to `install-plan-opt` (must pass `0` failures, including existing 264+ controls from Track 1 plus `test_position_batches.py`, `test_early_layout_dominance.py`, `test_finite_layout_bound.py`, `test_layout_bounds.py`, `test_priority_policy.py`, `test_certified_layout_resolution.py`, `test_batched_search_native.py`, `test_search_incumbent.py`, `test_search_schedule.py`, `test_search_session.py`, `test_step1b_observability_and_direct_deps.py`).
2. Add and pass dedicated behavioral suite `test_wave_a_layout_tie_pruning.py` proving ALL 7 behaviors:
   - **B1 (Exact-tie pruned after certification)**: Once a valid certified incumbent exists with 8-dim score `S`, additional grasp/heading alternatives with the exact same 8-dim score `S` (both on the same `position.key` and on another pose with score `== S`) are NOT dispatched to native local/connection/certification and emit `position_layout_tie_pruned` with `scope='certified_layout_tie_not_infeasibility'`.
   - **B2 (Same-depth strictly-better NEVER pruned — critical!)**: Given a certified incumbent at `(False, 10, True, 0.20, 900, 6, 0.0, 0.0)`, a later candidate at the **EXACT SAME 2-dim prefix `(False, 10)`** with strictly better 3rd–8th field (e.g., `not_corner=False`, or smaller `gap_excess_m=0.05`, or smaller `unusable_cells=820`) MUST NOT be pruned and MUST win as the new incumbent!
   - **B3 (Later strictly-better depth NEVER pruned)**: Given a certified incumbent at `depth=12`, a later `depth=10, corner=True` candidate (arriving via `compact_placements`, `frontier`, or `retained`) MUST NOT be pruned and MUST replace the incumbent.
   - **B4 (Uncertified / failed candidate NEVER triggers tie pruning)**: If a candidate with score `S` fails IK, connection, or certification (`valid=False`), no incumbent at `S` exists, so alternative grasps/branches with score `S` MUST still run normally!
   - **B5 (Flag OFF = exact legacy preservation)**: With `prune_certified_layout_ties=False`, tie candidates still execute identically to `2480ba4c` (zero regression to existing tests/defaults).
   - **B6 (`adjacent_depth_regions=True` safety)**: When `adjacent_depth_regions=True`, exact-tie pruning is disabled so `CertifiedLayoutSelection` area-tolerance semantics are never violated.
   - **B7 (Resource & cursor hygiene)**: When tie pruning breaks out of `run_position_work` or drops `deferred`/`pending` positions, all unfinished cursors are closed and released from `session.active_consumers`, `session.enforce_limit()` / shadow accounting remains exact, and `session.pinned` retains only the adopted incumbent.
3. Fixed native witness recheck (`15` archived witnesses against pinned `B0` native binaries): `0` verdict differences.

### Gate `G2-WA` — Matched Alternating Scored A/B Matrix (`B0` vs `WA`, 3 seeds × 2 = 6 units) + Single-Factor `seed1` Toggle Check
- **Primary 6-unit alternating matrix**:
  - `B0`: frozen `install-plan-opt-base` (`2a072a35`, Atlas OFF)
  - `WA`: clean committed `install-plan-opt` (`2480ba4c + Wave A`, `--prune-certified-layout-ties`, Atlas OFF, pinned `B0` native binaries)
  - Order on `CPU 10/11`, `ROS_DOMAIN_ID=224`, sequential, no Gazebo, `dirty == 0`:
    `seed0: B0 -> WA`, `seed1: WA -> B0`, `seed2: B0 -> WA`.
- **Single-factor isolation pair (2 units on `seed1`, alternating `WA_off -> WA_on` or reusing `seed1_WA`)**:
  - Run `seed1_WA_off` (`install-plan-opt` with `--prune-certified-layout-ties` OFF) paired against `seed1_WA` (ON) to isolate Wave A's pure single-factor effect separately from Track 1 (`2480ba4c`).
- **Aggregation & reliability statement**:
  - Primary gate is a **finite 3-seed paired AND (`3/3` pairs)** on archived `2.01 m` `inputs03` case 0. It verifies paired speedup and layout non-regression on this frozen cohort only; it does **not** estimate fleet reliability or multi-box bin capacity. Any missing/incomplete unit sets affected bars to `not_evaluated` (never dropped or zero-filled).
- **Required observations (ALL must pass)**:
  1. **Capture, hygiene & isolation (`6/6` + single-factor control)**: `PLAN_READY`, `all_valid == True` (6 valid native legs, certificate ID matches raw `sha256(req + resp)`), `capture_complete == True`, `replay_possible == True`, exclusive timeline closure `<= 1e-6 s`, raw/stored SHA `0` errors, `0` surviving native processes, `314+/314+` Python modules match clean source, native binary SHA-256 identical to `B0`, `Atlas active == False`.
  2. **Zero 8-dim layout degradation (`3/3` pairs)**: `WA` selected 8-dim `layout_comparison_key <= B0` (lexicographically equal or strictly better on all 3 seeds); report occupied box corners and orientation for every unit.
  3. **Exact-tie waste eliminated (`3/3` pairs)**: post-winning-incumbent exact-8d-tie certification RPCs reduced by **`>= 90%`** vs paired `B0` (expected: `0`–`1` vs `21`–`25` in `B0`).
  4. **Whole-preparation wall speedup (`3/3` pairs)**:
     - **Median total preparation wall reduction `>= 50%`** vs paired `B0` (target `<= 165 s` against `~330–344 s` `B0` median);
     - **Every single seed (`3/3`) total wall reduction `>= 35%`** vs paired `B0` (strong enough to clear `35%` cleanly even under existing native IK variance!).
     - Also report `first_certificate_s`, time to winning 8-dim layout, post-winning producer tail time, total native calls (`local`/`ik`/`connections`/`certifications`), and `seed1` single-factor `WA_off` vs `WA_on` delta separately without summing overlapping intervals.
  5. **Peak RSS & trajectory duration audit**:
     - `max(peak_RSS_WA) <= max(peak_RSS_B0) + 32 MiB` (and well below `2 GiB` cap).
     - Report `nominal_duration_s` for all units; flag any seed where `WA` nominal duration exceeds paired `B0` by **`> 15%`** (and analyze cause; if `> 15%`, treat as a review flag before promotion).
     - **Honest shortfall rule**: If `WA` passes `G1-WA` and zero layout degradation, and eliminates `>= 90%` of tie certifications, but producer exhaustion overhead keeps wall reduction below `50%`, report the exact measured breakdown honestly (do NOT shorten `1200 s` budget, lower `BRANCHES_CAP`, or relax certification).

### Gate `G3-WA` — Commit, Report, and Evidence Closure
- Clean commit on `perf/planning-demand-digests-20261210` in `/tmp/elfin-planning-demand-v2` (`dirty == 0` throughout scored runs).
- Report: `/tmp/elfin-planning-demand-v2/docs/status/PLANNING_WAVE_A_LAYOUT_TIE_PRUNING_20261211.md`.
- Evidence manifest: `/tmp/elfin-planning-demand-v2/docs/status/evidence/planning_wave_a_layout_tie_pruning/20261211/manifest.json`.
- Eng role note in primary workspace `docs/agents/eng/`. No `agent_complete.sh` / mailbox mutation required.

## 5. Debug Evidence & Dump Matrix (`.cursor/rules/debug-evidence.mdc`)

| Boundary | T1 trace (every scored run) | Failure trigger | T2/T3 payload (preserved before teardown) | Pre/post window | Format & size budget | Replay / inspection command |
|---|---|---|---|---|---|---|
| Preparation request / response & schedule | Input SHA, wall/CPU/RSS, terminal reason, `slots/native/branches`, `first_certificate_s`, winning-layout timestamp, selected 8-dim `layout_comparison_key`, `nominal_duration_s`, exclusive closure | Non-`PLAN_READY`, closure `> 1e-6 s`, `WA` layout `> B0`, nominal duration `> B0 * 1.15`, or wall cut `< 35%` | `prepare_request.cdr.gz`, `prepare_response.cdr.gz`, `parameters.yaml`, `memory.jsonl`, full incumbent & tie-prune ledger | Full single-request scope (`<= 1200 s`) | `.cdr.gz` + JSON, `<= 40 MiB/unit` | `planning_step0_replay.py --inputs ...` + `audit.py` |
| Layout dominance & tie-pruning boundary (`PositionBatchSource` / `BatchedSearchPlanner`) | Counts of `position_layout_dominated` (`>`), `position_layout_tie_pruned` (`>=` full 8-dim), `position_batch`, `pending`/`deferred` drops, `priority_search_result` | Strictly-better `<` candidate pruned, partial-prefix `==` pruned, tie still dispatched to certification, or cursor/session leak | Trace excerpt around incumbent adoption & all `position_layout_tie_pruned` events, candidate 8-dim scores vs incumbent 8-dim score | Incumbent adoption + all subsequent batches until exit | JSON / JSONL, `<= 25 MiB/unit` | `pytest test_wave_a_layout_tie_pruning.py` + trace tie auditor |
| Producer exhaustion tail (`preparation.py`) | Post-winning-incumbent wall time in `placement_frontier`, `compact_placements`, `contact_proposal`, `contact_quality`, `bound_placement_admission` | Post-winning producer tail `> 25 s` or unexpected `SLOTS_CAP`/`BRANCHES_CAP` | Stage-cost breakdown JSON + non-scored diagnostic trace (`diag_seed0/`) | Winning incumbent timestamp to `search_finished` | JSON, `<= 15 MiB/unit` | `stage_costs.json` analyzer |
| Native `local` / `ik` / `connection` / `certification` boundaries | Per-stage call counts, native `elapsed_s`, `valid`/`incomplete`, per-cert 8-dim score, `certificate_id`, raw/stored SHA | Any `all_valid != True`, cert identity mismatch, or lost native process | Full captured `.cdr.gz` request/response + `terminal` JSON + node logs | Failing RPC + owning candidate | `.cdr.gz` + JSON, `<= 120 MiB/unit` | `verify_capture.py` + fixed-witness native rechecker |
| Isolation & process health | Pre/post primary `install/` fingerprint, `installed_test_origins`, pinned native SHA-256, `runtime_health` samples, PID exit check | Non-isolated import, native hash mismatch, lost node, or dirty worktree | `isolation_verification.json`, `native_pin.json`, `main_install_delta.json`, `active_process.json` | Pre-run to post-teardown | `.json` / `.json.gz`, `<= 5 MiB/unit` | `verify_isolation.py` + `runtime_health` audit |

- **Storage, compression & retention**:
  - Max per scored unit `<= 200 MiB` gzipped; max total campaign `<= 2.0 GiB`.
  - T1 trace overhead `<= 2%`, symmetric across `B0` and `WA`.
  - **Retention**: Never delete or overwrite failed runs; preserve all failed attempts under numbered dirs (`attempt01`, ...) and verify `manifest.json` (`capture_complete == true`, `replay_possible == true`, `raw_sha_errors == 0`) before teardown.
