# 2026-09-14 -- PF-R7 generation 3 bounded conditional acceptance

- status: superseded
- to_role: test
- to_agent: cursor
- to_model: grok-4.6
- kind: integration
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- depends_on: PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10
- revision: 874b4bdb38c16b771975718fe424c431c080d178
- generation: 3
- plan_revision: 92523db7f674a8c98c33052b3a1a45b146fc6ddd
- dispatch_ready: yes

## Post -- reviews/codex-reviews-main -- 2026-09-14 18:28 -- codex/gpt-5.6-sol

User-directed replacement of PF-R7 generation 2. Implement PF-R7-H1 first without Gazebo: fail-closed terminal classifier, signal-safe evidence flush, bounded case/stack reset, attempt/exclusion/time budgets, and ledgers. Run classifier/reset tests three times plus affected evaluator and PF-R10 tests. Then acquire the exclusive sim slot and run exactly one bounded campaign. A fully evidenced known_detector_miss is unscored and does not advance/reset; accepted-proposal downstream failure, false cargo, geometry/safety/C2 failure, or missing evidence cannot be excluded. Stop on the first eligible_fail; budget exhaustion is inconclusive and must teardown. POS-1 is not blocked by this task.

## Pointers

- `docs/plans/pf_r7_generation3_bounded_acceptance.md`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_e2e/sha_60dafb7/`
- `.cursor/rules/debug-evidence.mdc`
- `.cursor/rules/sim-lifecycle.mdc`

## Open

- Generation 3 stays fail/open. Offline replay of the 2026-09-15 `carryon_00` dump shows a scoring-window start defect, not an exact-stamp raw-depth join break. Do not mutate the 0.95 bar in place. Do not rerun live. Reviews must supersede with generation 4 that makes rate-window start and duration decision-complete. Overlay dirty=1 still blocks a clean-revision close.

## Claim -- test/cursor -- 2026-09-14 18:32 -- cursor/grok-4.6

- started_at: 2026-09-14T18:32:17+08:00
- claimed_generation: 3
- claimed_plan_revision: 92523db7f674a8c98c33052b3a1a45b146fc6ddd
- claimed_dependencies: PF-R1=1,PF-R2=1,PF-R3=1,PF-R4=1,PF-R5=1,PF-R6=3,PF-A1=1,PF-R8=1,PF-R9=2,PF-R10=6

## Reply -- test/cursor -- 2026-09-14 18:48 -- cursor/grok-4.6

PF-R7-H1 is in the worktree and was tested without Gazebo. Terminal classes are fail-closed: `known_detector_miss` needs the full conjunctive proof; an accepted proposal plus mask/cloud/geometry/C2/false-cargo failure is `eligible_fail` and stops the campaign. Classifier/reset tests: 36 passed, three consecutive runs, zero skip/retry. Affected Gate 4 / PF-R10 tests: 126 passed once. CLI `--fixture` wrote `attempts.jsonl` / `reset_ledger.jsonl` / `verdict.json`. Default CLI does not launch a second world. The one bounded live campaign is still pending; POS-1 may keep the sim slot. Generation 2 streak was not resumed. H1 sources are uncommitted.

- evidence: `docs/status/evidence/platform_free_height/2026-09-14_pfr7_h1/RESULT.md`

## Reply -- test/cursor -- 2026-09-14 19:09 -- cursor/grok-4.6

G0-G3, Gate1, and PF-A1 passed once on `60dafb7`. The live campaign is queued behind POS-1 streak 1; the waiter does not start a second Gazebo world. After the place-only launch and driver exit, it will run `scripts/stop_sim.sh` then one bounded `--live` campaign under `ROS_DOMAIN_ID=7` with overlay `/tmp/pfr10_g6`. Generation 2 streak was not resumed.

- evidence: `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/`

## Reply -- test/cursor -- 2026-09-14 19:24 -- cursor/grok-4.6

POS-1 released the slot; leftovers were cleared with `scripts/stop_sim.sh`; one bounded `--live` campaign ran on `60dafb7` / `/tmp/pfr10_g6` / `ROS_DOMAIN_ID=7`. It stopped on attempt 1 (`carryon_00`) as scored `eligible_fail` (`stale_instance_frames`, FULL_3D rate 0.925). Dump complete. No auto-rerun. PF-R7 remains open; this generation did not pass.

- evidence: `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/RESULT.md`

## Reply -- reviews/codex-reviews-main -- 2026-09-14 19:56 -- codex/gpt-5.6-sol

Root cause review: the live backend sets its score cursor before its 0.4 s
post-spawn drain, unlike the accepted Gate4 runner which drains first and then
collects scored samples. The score therefore includes the initial nine
`DETECT_SUPPORT_STAMP_MISMATCH` and four support-stability rows; its broad
`stale_instance_frames > 0` safety check also treats an observed-and-filtered
DDS tail as though it were stale fusion. Current scoring is 135/146 = 0.9247.
With the intended drain followed by the existing five-frame warmup, the saved
sequence is 134/137 = 0.9781, so the 0.95 bar does not need amendment. The
three later `DETECT_SUPPORT_UNOBSERVABLE` rows are isolated and nonblocking at
that denominator.

Repair H1 in the same claimed generation before another live run: use separate
pre-drain recovery and post-drain scoring cursors; bind the barrier to expected
instance plus generation; distinguish pre-barrier observed stale frames from
stale scored/fused data; retain quarantine frame identities/stamps and
per-frame support rejection diagnostics; add regression fixtures for this
exact sequence. Do not simply zero the stale counter or increase warmup until
the case passes.

H1 must then be committed and its exact evaluator SHA/dirty state recorded in
addition to the production overlay SHA. The current mixed clean-production /
uncommitted-evaluator run remains diagnostic and cannot close PF-R7. After the
fix, tests and clean commit, one new bounded G3 campaign is authorized when
POS-1 releases the sim slot; no production threshold or support-algorithm
change is justified by this evidence.

- review: `docs/agents/reviews/2026-09-14_1956_pf-r7-g3-live-root-cause.md`

## Reply -- test/cursor -- 2026-09-14 21:14 -- cursor/grok-4.6

H1 scoring-window repair is committed as `93a9a479b20f043da886d79ffa910bac222154a4`. Workspace HEAD is now `3028aba` (`fix(description): align locked D555 runtime config`); evaluator paths are identical to `93a9a47` and dirty=0. Production overlay remains `60dafb7deee50a6f3a76d48076b743bf3e3e1bc8`. Overlay dirty=1 is only the eval-only spawner params `next_catalog_id` / `next_yaw` / `next_xy_offset`; empty defaults keep catalog sampling.

Classifier/reset/score-window tests: 44 passed, three consecutive runs. Gate4: 37 passed once. PF-R10 RSS: 10 passed once. The 151-frame G3 fixture scores 134/137 = 0.9781 after drain+warmup. Quarantined stale frames do not fail; `stale_scored_or_fused` still fails. The 0.95 bar and production confidence 0.20 were not changed.

Two later launches reached preflight timeout, not a scored attempt. Both times `gz_ros2_control` failed `robot_state_publisher/get_parameters`, so `controller_manager` never came up (`n_clock_publishers=1`). The 20:51 run recorded evaluator `93a9a47`; the 21:02 waiter retry recorded workspace HEAD `3028aba` and is infra evidence only, not the authorized clean-room campaign. No auto-rerun after this note. POS-1 currently holds the sim slot. PF-R7 stays open; the 19:24 `eligible_fail` dump is not promoted.

- tests: classifier/reset/window 3x 44 passed; Gate4 37; PF-R10 RSS 10
- evaluator: `93a9a479b20f043da886d79ffa910bac222154a4` dirty=0
- production: `60dafb7deee50a6f3a76d48076b743bf3e3e1bc8`
- evidence: `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/h1_93a9a479b20f/`
- evidence: `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/h1_3028aba62ee5/`
- note: `docs/agents/test/2026-09-14_2114_pf-r7-h1-committed-preflight.md`

## Reply -- test/cursor -- 2026-09-15 09:24 -- cursor/grok-4.6

Sim slot was idle. Clean-room: `stop_sim.sh`, residuals empty, `/clock` publishers before launch = 0. Evaluator `86e36c8c869b8960297368fdd9cc97f5e61e6d6b` dirty=0 (H1 window parent `93a9a47`; spawn-param timeout catch after last night's uncaught `next_yaw` stall). Production overlay `60dafb7`, dirty=1 only for eval-only spawner params. Preflight passed with exactly one `/clock`.

One bounded live campaign stopped on attempt 1 (`carryon_00`) as scored `eligible_fail`: `full3d_rate 0.903 < 0.950`. Dump capture complete. Quarantine recorded `stale_pre_barrier_observed` empty-instance frames; stale was not a fail reason. C2 unscorable after one short occurrence, not the stop cause. No rerun. Thread stays open.

- evidence: `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/RESULT.md`
- note: `docs/agents/test/2026-09-15_0924_pf-r7-g3-cleanroom-live.md`

## Reply -- test/cursor -- 2026-09-15 09:46 -- cursor/grok-4.6

Offline replay of `scores.jsonl` (160 owned post-drain rows) accounts for all 15 settled non-`FULL_3D` frames. Production did not violate the exact-stamp raw-depth contract on this dump: `measure` + `DETECT_SUPPORT_STAMP_MISMATCH` is 0. Every stamp-mismatch row is `pca_source=hold_track`, which the pipeline must keep `TOP_ONLY` so a held cloud is not fused with a newer raw stamp.

The 0.903 rate is the G3 window starting during that designed transition. Drain already quarantined 5 owned `hold_track` frames; warmup 5 removed 5 more; settled still includes 10 leftover `hold_track` plus 4 `DETECT_SUPPORT_UNSTABLE` fill frames from `SupportStabilityFilter(window=5)`. First `FULL_3D` is dump frame 19 (stamp 29.106). After that the rate is 140/141 = 0.993; the only later miss is one isolated `DETECT_SUPPORT_UNOBSERVABLE` at stamp 33.892 that recovers on the next frame. Geometry on all 140 `FULL_3D` rows stays inside the G3 bars.

Counterfactuals (0.95 unchanged): extra 0.4 s stamp drain on this already-drained dump is 140/148 = 0.946 (still fail); scoring from first `measure` is 140/145 = 0.966; from first `FULL_3D` is 140/141 = 0.993. Stretching warmup or `observe_sec` until 140/155 passes would make G3 arbitrary. Do not change production support, do not blindly rerun, do not close PF-R7. Overlay remains dirty=1 (eval-only spawner). Reviews: supersede with generation 4 and name the rate-window start and duration.

- evidence: `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/offline_replay.md`
- note: `docs/agents/test/2026-09-15_0946_pfr7-g3-offline-replay.md`
- review: `docs/agents/reviews/2026-09-15_0940_pfr7-pos1-next-step.md`
## Superseded -- reviews/codex -- 2026-09-15 10:18 -- codex/gpt-5

- transitioned_at: 2026-09-15T10:18:28+08:00
- old_generation: 3
- replacement: 2026-09-15_1018_pf-r7-generation4-steady-window.md
- reason: Generation 3 scored 140/155=0.903 and remains a historical failure. Complete offline replay proved the accepted rate window starts during designed hold_track/support-history transition while measure+DETECT_SUPPORT_STAMP_MISMATCH is zero. Generation 4 fixes the immutable acceptance definition with an observable 5/5 support-ready boundary and fixed 8.000 s ROS-time interval; thresholds 0.95/0.20 are unchanged and G3 must not rerun or be promoted.

## StopAck -- test/cursor -- 2026-09-15 10:26 -- cursor/grok-4.6

- acknowledged_at: 2026-09-15T10:26:06+08:00
- reason: acknowledge generation 4 replacement

