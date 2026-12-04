# 2026-09-15 -- PF-R7 G7 claimed execution plan

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: open
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- generation: 7
- plan_revision: 22c5a5c8107521e13519eff9dd3bc18180e90260
- revision: d08963605c1fdbcb26a5a573ddeb510ad6aa1a73
- started_at: 2026-09-15T16:12:53+08:00
- completed_at: n/a

## Summary

Claimed mailbox `Q-20260915-2`. G6 StopAck is recorded; G6 will not be resumed. This note freezes the G7 execution plan against committed plan revision `22c5a5c8107521e13519eff9dd3bc18180e90260`. No G7 worktree, overlay rebuild, Gazebo, or live has started.

## Requirement

Eval-only PF-R7 generation 7 from clean `d08963605c1fdbcb26a5a573ddeb510ad6aa1a73`. Import prior standard classes with `standard_02` as a valid known miss, scan only `standard_10..15` until nine `proposal_available` standard seeds exist, then run exactly one unchanged-threshold three-slot live. Production 0.20 / 0.95 / 1.4 s / 8.000 s, C2, and resource bars stay fixed. Any failure, seed exhaustion, or incomplete evidence stops after T2 flush and sim cleanup; no automatic rerun.

## Plan

1. Create satellite worktree `/tmp/pfr7_g7` and branch `agent/test/pfr7-g7` from exact `d089636`. Keep `AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws`. Primary workspace stays dirty and is not the evaluator.
2. Implement only in the allowed eval scope: `scripts/pf_r7_*`, `src/luggage_perception/luggage_perception/eval/`, focused tests, G7 evidence, and this role note. Entry point: `/tmp/pfr7_g7/scripts/pf_r7_generation7_live.sh` with `offline`, `scan`, and `live`.
3. Tighten offline preflight: set `YOLO_OFFLINE=1`, `ULTRALYTICS_OFFLINE=1`, `YOLO_AUTOINSTALL=false`; child must see `ultralytics.utils.AUTOINSTALL == False`. Replay G6 `standard_02` dump `.../pfr7_g6/rev_d089636.../live/slot2/attempt08` within 30 s. Require finite GT bbox, finite confidence `<0.20`, finite IoU `>=0.50`. Reject G6 `fallback=below_floor_cargo_without_projected_gt` (`gt_bbox=null` / `iou=null`). Any null/non-finite proof, timeout, install, or cache mutation exits before Gazebo as `offline_dependency_unavailable` or `evidence_invalid`.
4. Offline tests, three consecutive focused runs then Gate4 and RSS once, all zero fail/skip/retry, logs under `offline/`:
   - focused: `test_pf_r7_g4_steady_window.py`, `test_pf_r7_classifier.py`, `test_pf_r7_campaign.py`, `test_pf_r7_score_window.py`, `test_pf_r7_g5_scan.py`, `test_pf_r7_g6_offline_lock.py`, `test_pf_r7_g7_seed_reserve.py`
   - once: `test_pf_g4h_evaluator.py`, `test_pf_r10_g6s_rss.py`
   - new tests must prove G6 `standard_02` override, import reject rules, scan-only `standard_10..15`, stop-at-nine, carryon/large unchanged, no seed wrap, and null-IoU preflight fail-close.
5. Import ten prior standard rows into `scan/imported_prior_standard.json` with source path, commit, and SHA-256. Do not rescan `standard_00..09`.
   - `proposal_available`: `standard_00,01,06,07,09`
   - `known_detector_miss_valid`: `standard_02` from G6 live attempt 08 (conf 0.0243, IoU 0.9475)
   - `known_detector_miss_valid`: `standard_03,04,05,08` from G4/G5 scan
6. Exclusive Gazebo only after offline pass and a clean-room check (`gui:=false`, `use_rviz:=false`, `ROS_DOMAIN_ID=7`, PID `/tmp/elfin_humble_sim.pid`, exactly one `/clock`). Scan `standard_10..15` once in that order; stop as soon as nine `proposal_available` seeds exist. Freeze them in seed order to `scan/live_seed_matrix.json`. Carryon and large must byte-match the G6 imported matrices. Scan observe ends on a proposal, a valid miss proof, or the 1.4 s deadline plus dump flush; do not spend the 8.000 s geometry window. If fewer than nine after `standard_15`, record `inconclusive/perception_availability_blocked`, tear down, and do not start live.
7. After scan teardown and a fresh clean-room check, run exactly one live. Standard uses the nine frozen seeds; carryon/large remain the 16-seed G6 matrices. Seeds do not wrap. Workload: three consecutive slots, two eligible cases per size per slot. Immutable bars stay 0.20 / 0.95 / 1.4 s / 8.000 s, C2 lag/RSS, and zero residuals.
8. Stop after durable T2 plus `scripts/stop_sim.sh` on eligible failure, evidence/infrastructure invalid, clock/C2/budget failure, or seed exhaustion (`inconclusive/seed_exhausted`). Do not retune, reuse seeds, lower the nine-seed gate, or run a second G7 live.
9. Pass only on one clean exact descendant of `d089636` with all five completion gates. Then commit in the worktree, write the final test note, and `scripts/agent_complete.sh --outcome pass`. Otherwise return blocked/inconclusive to reviews with evidence.

## Commands

- `not run`: worktree, tests, preflight, scan, and live are the next execution turn, not this claim.

Planned driver after `/tmp/pfr7_g7` exists:

```
cd /tmp/pfr7_g7
AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws \
  scripts/pf_r7_generation7_live.sh offline
AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws \
  scripts/pf_r7_generation7_live.sh scan
AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws \
  scripts/pf_r7_generation7_live.sh live
```

## Evidence

- planned root: `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_<full-commit>/`
- G6 stop evidence: `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g6/rev_d08963605c1fdbcb26a5a573ddeb510ad6aa1a73/live/verdict.json`
- G6 `standard_02` miss: `.../live/slot2/attempt08` and `live/miss_ledger.jsonl`

## Result

- claimed; execution not started
- G6 StopAck recorded; no G6 rerun
- Gazebo not launched this turn (no pidfile, no owned stack)

## Pointers

- `docs/plans/pf_r7_generation7_deeper_standard_matrix.md`
- `docs/agents/discuss/2026-09-15_1600_pf-r7-generation7-seed-reserve.md`
- `docs/agents/discuss/OPEN.md` row `Q-20260915-2`
- `d08963605c1fdbcb26a5a573ddeb510ad6aa1a73`
- `22c5a5c8107521e13519eff9dd3bc18180e90260`
