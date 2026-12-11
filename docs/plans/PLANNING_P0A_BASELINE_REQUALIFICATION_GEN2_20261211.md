# P0-A Baseline Requalification — Generation 2 (Closed Runtime Closure + Differential Test-Debt Gate)

- role: reviews · agent: antigravity · status: dispatch_ready
- owner: `codex/gpt-6-astra` (Astra high, direct handoff — no `OPEN.md` row)
- lineage: supersedes the **gate definitions** `G0-P0A` and `G1-P0A` of `PLANNING_P0A_TOOL_ARM_SELF_COLLISION_REPAIR_20261211.md` (`2e95f31f`, generation 1). Generation-1 product scope, controls `C1..C5`, `G2-P0A` acceptance bars and all budgets are unchanged.
- product revision under test: **`a93755853b7717cfdee52a8b052cbd41e736c9cf`** (no product source change is authorized by this plan)
- plan base revision: `6a4739a4` (generation-1 report commit)
- generation-1 outcome input: `docs/status/PLANNING_P0A_SELF_COLLISION_REPAIR_20261211.md` (BLOCKED: G0 418 diffs, G1 41 failures, G2 5/5 PASS)

## 1. Why generation 2 (direct observations → mechanism → decision)

**Direct observations (generation-1 evidence).**
1. The generation-1 runtime sourced the mutable main `install/` as underlay, with only `luggage_description` and `luggage_planning` shadowed by `install-plan-opt` (gen-1 plan §3 lines 87–101 — a defect in **this reviews plan**, not in Codex's execution).
2. A concurrent main-workspace `colcon build --packages-up-to luggage_planning …` wrote main `install/` until 19:00:59; the first scored prepare request was written 18:58:13. Content changes in main `install/` include `luggage_mapping/{grid_g,observer,source}.py`, `uld_occ_observer` binaries/libs and `joint_command_capture`.
3. Source-established mechanism: `joint_operation/{prepare_node,map_source,runtime_ports,observer,preparation_refresh,view_owner,cargo_journal}.py` import `luggage_mapping`. `colcon list --packages-up-to luggage_planning` = `elfin_control elfin_description elfin_moveit_config luggage_description luggage_mapping luggage_msgs luggage_packing luggage_perception luggage_planning uld_occ_observer`.
4. G1: 41 installed-pytest failures; `test_failure_attribution.json` reports `current_only = []` and all 41 reproduce on exact `2e95f31f` Python sources (43 baseline failures).

**Consequence.** The five G2 units may have loaded two different `luggage_mapping` versions (seed0 process start before the external build finished; later units after). Their safety verdicts stand as observations, but they **do not share one runtime identity** and cannot anchor Line 2/3 A/B comparisons. The gen-1 G0 bar (“0 changes under main `install/`”) depends on other agents’ activity and is not controllable by this task; the meaningful requirement is that **the task neither writes nor reads** mutable main trees.

**Decision.** (a) Build a self-contained runtime closure and prove no main-tree reads; (b) replace “0 changes in main trees” by “0 task writes + 0 runtime reads”; (c) replace “0 pytest failures” by a differential debt gate with a non-waivable safety-relevant subset; (d) rerun the five G2 units once each under the closed runtime to produce `P0A_base`.

## 2. Closed runtime closure (WP-R1)

- New isolated paths (authorized): `/tmp/elfin-planning-demand-v2/build-p0a-closed`, `install-p0a-closed`, `log-p0a-closed`. Do not modify `install-plan-opt` (gen-1 evidence) or `install-plan-opt-base` (`B0`).
- Build from the worktree at `a9375585` (clean, `dirty == false`):
  ```bash
  cd /tmp/elfin-planning-demand-v2
  source /opt/ros/humble/setup.bash
  colcon --log-base log-p0a-closed build --build-base build-p0a-closed --install-base install-p0a-closed \
    --base-paths src --packages-up-to luggage_planning \
    --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
  ```
- Runtime environment for every control, test and scored unit: **only** `/opt/ros/humble/setup.bash` then `install-p0a-closed/setup.bash` (never main `install/`, never `scripts/setup/env.sh` if it resolves `$_ws/install`), `/usr/bin/python3`, `PYTHONNOUSERSITE=1`, `taskset -c 10,11`, `ROS_DOMAIN_ID=224`, Atlas OFF, the gen-1 campaign-local NumPy 2.2.6 / SciPy 1.15.3 dependency links (re-verified by hash).
- Closure freeze: `closure_freeze.json` = SHA-256 of every file under `install-p0a-closed` + all native binaries + SRDF/URDF, written before the first non-scored rehearsal; re-hashed after the last scored unit (must be identical).

## 3. Acceptance gates (generation 2)

### G0-R: Isolation & provenance (all blocking)
1. **Zero runtime reads of main trees.** For every live process (prepare node, all native services incl. `trajectory_postprocess_worker`, auditor CLI): `/proc/<pid>/maps`, `/proc/<pid>/environ` (`AMENT_PREFIX_PATH`, `CMAKE_PREFIX_PATH`, `PYTHONPATH`, `LD_LIBRARY_PATH`, `PATH`) and the Python process's `sys.modules[*].__file__` contain **no path** under `/home/adamliao/work/elfin_humble_ws/install` or `/home/adamliao/work/elfin_humble_ws/src`. Sampled once after readiness and once after the unit ends, per unit. `ros2 pkg prefix` for all 11 closure packages resolves to `install-p0a-closed`.
2. **Closure immutability**: `closure_freeze.json` before == after (0 diffs).
3. **Zero task writes to protected trees**: every task-issued build/test/run command has install/build/log bases inside the authorized isolated paths or the evidence root (record the command ledger). Main `src/`, main `install/`: record before/after ledgers; diffs are **non-blocking observations iff** they are attributed to non-task git commits / colcon logs whose command line is not in the task ledger. Any diff attributable to a task command → BLOCKED.
4. `install-plan-opt-base`, `install-plan-opt` (gen-1) and all historical evidence roots (`planning_offline_*`, `planning_two_campaign_analysis`, `planning_trajectory_shape`, `planning_line1_diag_self_collision`, `planning_p0a_self_collision_repair/20261211` gen-1 files): **0** SHA/mtime changes.
5. Primary repo `task_src_delta == 0`; 0 residual task processes; clean commit(s) on `perf/planning-demand-digests-20261210`.

### G1-R: Controls & differential test debt (all blocking)
1. Native `ctest` (`luggage_planning`, `luggage_description`) in `build-p0a-closed`: **0 failures**.
2. `C1..C5` exactly as gen-1 §4, re-run against `install-p0a-closed` (C4 must again give exact 9/14 reject `A2,A3,A4,A5,A7,A8,B2,B4,B5` and 5/14 pass `A1,A6,B1,B3,B6`; unmodified archive refused).
3. Full installed `pytest` for `luggage_description` and `luggage_planning` in the closed runtime, **and** the exact `2e95f31f` Python sources run in the same closed runtime (same attribution method as gen-1):
   - `current_only == 0` (a failure present at `a9375585` but absent at `2e95f31f`, by node ID) — else BLOCKED.
   - **Non-waivable subset**: any failing node ID whose file is touched by `git diff 2e95f31f..a9375585`, or whose name/body references `srdf`, `acm`, `allowed_collision`, `touch_link`, `collision_policy`, `self_collision`, `tool_arm`, or `DEFAULT_TOUCH_LINKS` → BLOCKED even if it also fails at baseline. Produce the grep evidence.
   - All remaining shared failures go to `g1r/test_debt_ledger.json` (node ID, category, baseline reproduction, one-line cause). Baseline-only failures that now pass are listed separately. The debt ledger is disclosed, not repaired here.
   - Per-unit reliability: this is an AND over node IDs; the gate distinguishes a regression (new node failing) from pre-existing debt, which the gen-1 “0 failures” bar could not.

### G2-R: Scored replanning under the closed runtime (blocking; establishes `P0A_base`)
- Non-scored rehearsal first (readiness, identity preflight with renewed `expected_model_sha256`, process-path check of G0-R.1). Rehearsal failures consume no unit; bound by wall clock and record.
- Units, **once each**, in this order: `inputs03 seed0`, `seed1`, `seed2`, `A2 seed0`, `B2 seed0` — identical inputs, derivation helper, budgets (`1200 s / 32 slots / 64 native / 32 branches / 2 GiB`), EIT* V2, `ordered`, direct-check OFF, `priority`, `demand`, `prune_certified_layout_ties=False`, Atlas OFF, archived 2.01 m geometry.
- Per-unit PASS bars (unchanged from gen-1): `PLAN_READY`; six-leg native certificate; strict sample gap ≤ 10 ms; independent 24-pair tool↔arm FCL audit clear under the 1 mm policy (raw minimum reported); raw request+response SHA binding; A2/B2 support ratio 1.000, centroid in hull, zero box overlap; stage-time closure ≤ 1e-6 s. Gate = AND of 5 units (smoke, not reliability estimate). A failed unit is preserved and **not rerun**; G2-R → BLOCKED.
- Observations (non-gating, must be reported): prepare s, first cert s, winning-8D first s, nominal six-leg / carry s, exclusive-category and selected-leaf tables (gen-1 format), trace MiB, peak simultaneous RSS (5 s sampling), terminal reason & quota use, max carried-box tilt, raw minimum tool↔arm distance. Add a column comparing each unit to its gen-1 value (descriptive only; no speed claim).

### Verdict
`P0A_base` = `install-p0a-closed` closure SHA + `a9375585` + G2-R metrics, **only if G0-R, G1-R and G2-R all PASS**. Otherwise BLOCKED with the failing bar named; no waiver by attribution.

## 4. Dump matrix & artifacts
Evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen2/` (do not touch gen-1 files).

| Artifact | Trigger |
|---|---|
| `closure_build.log`, `closure_freeze.json`, `closure_after.json` | always |
| `process_paths/<unit>_{ready,end}.json` (maps, environ keys, sys.modules files) | every live session incl. controls |
| `task_command_ledger.json`, `protected_before/after*.json`, `protected_attribution.json` | always |
| `g1r/ctest.log`, `g1r/c1_c5_results.json`, `g1r/pytest_current.xml`, `g1r/pytest_baseline.xml`, `g1r/test_debt_ledger.json`, `g1r/nonwaivable_scan.json` | always |
| `g2r/<unit>/` raw request/response bytes, derivation, identity, native logs, RSS, trace, certificate, independent audit, breakdown | every unit, pass or fail |
| `failed_attempts.json` | any failed build/test/rehearsal/unit |
| `verification.json`, `manifest.json` | always |

Report: `docs/status/PLANNING_P0A_BASELINE_REQUALIFICATION_GEN2_20261211.md` (gate table first, then G2-R tables, debt ledger summary, limits).

## 5. Out of scope / not_evaluated
Product code changes; Line 2/3 acceleration; Line 1 layer fallback; trajectory shape/tilt limits (B2 104.7° remains an open observation); suction retention; P0-B; S30 numerical audit; deploy receipt requalification; hardware/Gazebo.

## 6. Next step after PASS
Freeze the Line 2 (Wave A2 producer tail + trace/RSS guard) + Line 3 (base-world `CollisionObject` reuse + lazy carry/retreat scenes) acceleration plan against the `P0A_base` closure, using the same closed-runtime rule for all A/B units.
