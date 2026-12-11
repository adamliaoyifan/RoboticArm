# 2026-12-11 -- Parameterized occupancy hysteresis and offline closure

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- base_revision: 18e6ae511b66d55db59895d86c206d0294a9b690

## Summary

WP-2 implements conservative stateful occupancy hysteresis, leaves the default disabled, and closes the requested fixed-input ablation plus production installation checks. WP-1 is independently committed as `04ceaa43`. No Gazebo or hardware execution was launched.

## Requirement

Direct user instruction: two independent commits on jerk5-observed-placement, preserve sensor defaults, cargo cap 2.0 and disabled atlas, no edits/staging of OPEN.md or existing untracked inputs. The later user clarification explicitly limits repairs to this change and requires separate reporting of baseline failures. Direct assignment is recorded here without mailbox-mutating lifecycle helpers because OPEN.md is frozen by the user.

## Changed

Added optional `occupancy_free_threshold` with neutral disabled configuration identity and a bound enabled identity. OccupancyGrid retains occupied keys inside the Schmitt band; mutations, Store/Block projection and checkpoint restoration use that authoritative state. Enabled checkpoints preserve the state explicitly and refuse ambiguous old probability-only restoration. Continuous misses clear occupied cells; unreachable thresholds below the clamp are refused. The default remains 0.5.

Added focused CTest, Python/native digest checks, fixed-input native replay/capture/scoring tools, observer/mapping documentation, and the required offline height-consumer row in AGENTS.md. Retained original experimental input files read-only. No unrelated sensor or planner policy was changed.

## Verification

- Three-box exact replay: 265 warm-up + 127 scored retained frames; 392/392 receipt key-count matches per model. M0 matches all sensor cells in four original snapshots with zero state/log-odds difference. Window flips M0/H1/H2/H3 = 18/2/2/0; only H3 stays occupied throughout.
- run03: 232 fixed frames; matching columns 176/207/215/224 out of 475. Two normalized replays per model yield equal SHA-256. +3.5 clearing takes 9/11/12/13 misses; all end FREE.
- Real bags: 2121 jerk5 and 567 jerk6 admitted slices, exact receipt key matches for every model. H3 jerk5 peak hole ratio improves 22.2682%→18.4211%, but spikes 185→210 and corridor additions 52. H3 jerk6 spikes 9→15 and corridor additions 11. All models have zero under-box UNKNOWN→OCCUPIED additions. Full tables and per-ROI metrics are in the report/evidence.
- Installed focused mapping/planning/G plus native digest cases: 598 passed, zero failures.
- Production build: passed=true; installed audit: 381/381, failures=[].
- Observer CTest: 17/21 pass. All four missing historical fixture failures reproduce on rebuilt 18e6ae51 baseline.
- Perception CTest: C++ frontend passes; Python 2603 pass, 22 fail, 51 skip. Baseline reproduces 21 failures; remaining optional callback logging case passes isolated in both versions. Combined-suite cause is not_evaluated.
- Broad WP-1: 3494 pass, 22 fail, 365 skip. All 22 failures reproduce on baseline; no unrelated fixes per user instruction.

## Result

Affected implementation and installation checks pass. No hysteresis candidate passes all adoption gates; default stays disabled. Global 100% CTest is not achieved because of the documented historical/input failures and combined-suite assertion; it is not claimed green. Live three-box retest, actual hardware operation, live performance and rejected upstream capture frames remain not_evaluated. External simulation retest is still needed to measure end-to-end behavior of WP-1.

## Pointers

- `docs/status/OCC_HYSTERESIS_OFFLINE_EVAL_20261211.md`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/decision.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/baseline_failures.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/installed_pytest.log`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/replay.sh`
- `docs/status/evidence/production_build/20261211_prepare_lifecycle_and_occ_hysteresis/manifest.json`
- `docs/status/evidence/production_build/20261211_prepare_lifecycle_and_occ_hysteresis/check_install.json`
