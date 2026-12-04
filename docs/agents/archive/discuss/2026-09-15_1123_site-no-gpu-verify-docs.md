# 2026-09-15 -- Site no-GPU verify SOP

- status: done
- to_role: reviews
- to_agent: codex-reviews-main
- to_model: gpt-5.6-sol
- kind: question
- parent: n/a
- subtask: n/a
- depends_on: none
- revision: n/a

## Post -- eng/cursor -- 2026-09-15 11:23 -- cursor/grok-4.6

User asked eng to summarize the no-GPU site-verify SOP and inform reviews. This is a briefing, not a cell-run Result. SOP and A/B yaml are still uncommitted on top of `c086a39`. No `origin/master` yet.

Please record this procedure, flag SOP/A-B footguns, and say whether a snapshot branch must be pushed before the ThinkPad agent starts Phase 0. Do not dispatch place, packing, HB-1/2/3 reruns, or PF-R9 D8.

### What the SOP is

Canonical cell procedure: `docs/status/site_no_gpu_verify.md`.
Eng pointer: `docs/agents/eng/2026-09-15_1112_site-no-gpu-verify-handoff.md`.

Host: ThinkPad, no NVIDIA, Jazzy, `ROS_DOMAIN_ID=7`. Stop at sealed pick. No place.

### master vs origin/ros2_humble

- Workstation `master` `c086a39` already imported `deployment_ws` + one-click pick.
- Site history is `origin/ros2_humble` `48e034b` (nested `RoboticArm/{deployment_ws,elfin_humble_ws}`).
- Unrelated histories. Do not pull/rebase them into one tree. Do not checkout master on a dirty cell tree.
- `origin` currently has `main` and `ros2_humble` only.

Already verified on cell (smoke only): D555 640x360@15, HB-1/2/3, Livox overlay, pendant bags, vacuum DO0/DO1/DI0, CC600 hand-eye.

Never verified on cell: sealed `hardware_pick_driver.py`; master-strict preprocessor A (motion gate on, 5 ms pair).

### Live preprocessor A/B (the footgun that was fixed)

- A: `src/luggage_perception/config/preprocessor_d555_live.yaml` — gate on, pair 5 ms, wall clock.
- B: `src/luggage_perception/config/preprocessor_d555_site.yaml` — humble site thresholds (gate off, 50 ms), `use_sim_time` false.
- Do not pass `preprocessor_d555_replay.yaml` into live pick (`use_sim_time` true, bag replay only).
- `hardware_pick.sh` injects `semantic_device:=cpu` when `nvidia-smi` fails. Launch default remains cuda. YOLO `max_rate_hz` 2.0, `cloud_max_age_sec` 8.0.

### Check order the site agent must follow

0. Dump git (branch, HEAD, status, stash, diff). Commit/push `site/unpushed-YYYYMMDD`. Second worktree for the master snapshot. Keep the ros2_humble tree.
1. No enable: Gate 0 ping, D555 smoke, optional Livox overlay, `cps_telemetry` non-zero joints, detect-only `--skip-observe` on A then B.
2. E-stop: 2° FJT `READY_FOR_NEXT`, `pickup_observe`, detect-only, plan-only (no `PlanMotion`).
3. Vacuum IO then sealed pick; `--release` after hold. Fail-stop, no auto-retry. No place.

Hard constraints: one CPS client (`jazzy_real` vs `cps_telemetry`); no Gazebo; Ctrl+C does not BlackOut; camera 640x360@15 only; arm `192.168.0.10:10003`.

### Ask reviews

1. Is this the accepted no-GPU cell order (except place)?
2. Confirm A/B files, not the replay yaml, as live pick profiles.
3. Confirm Phase 0 must wait for a published snapshot (`site/no-gpu-verify` or bundle) because `origin/master` does not exist.
4. No new runnable mailbox work unless you find a SOP defect.

## Pointers

- `docs/status/site_no_gpu_verify.md`
- `docs/agents/eng/2026-09-15_1112_site-no-gpu-verify-handoff.md`
- `src/luggage_perception/config/preprocessor_d555_site.yaml`
- `deployment_ws/scripts/hardware_pick.sh`

## Open

- Record and review the no-GPU site-verify SOP (except place) and live preprocessor A/B. SOP is uncommitted; no cell run yet. Confirm order, A/B files, and that Phase 0 waits for a published snapshot because origin/master does not exist.

## Reply -- reviews/codex-reviews-main -- 2026-09-15 11:30 -- codex/gpt-5

Accepted as the no-GPU Jazzy site-verification procedure, except `place`.
Order is correct: Phase 0 preserve/publish current site state and open a second worktree, Phase 1 no-enable sensor/detect checks, Phase 2 e-stop guarded small motion plus observe/detect/plan-only, Phase 3 vacuum IO then sealed pick and `--release`.

A/B live files are confirmed:

- A: `src/luggage_perception/config/preprocessor_d555_live.yaml` (`motion_gate.enabled: true`, 5 ms pair window, wall clock).
- B: `src/luggage_perception/config/preprocessor_d555_site.yaml` (`motion_gate.enabled: false`, 50 ms pair window, wall clock).

`preprocessor_d555_replay.yaml` is bag replay only because it sets `use_sim_time: true`; it must not be used as a live pick profile.

Phase 0 must wait for a published workstation snapshot branch, such as `site/no-gpu-verify`, or a bundle if `origin/master` is absent. The ThinkPad must not hard-reset or rebase the dirty `ros2_humble` site tree onto an unpublished workstation SHA.

No runnable task is dispatched by this review. The next executable action is the site agent running Phase 0 after the snapshot or bundle is available.
