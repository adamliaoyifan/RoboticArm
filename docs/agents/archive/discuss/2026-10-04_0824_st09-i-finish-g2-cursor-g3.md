# 2026-10-04 -- st09-i-finish-g2-cursor-g3

- status: open
- to_role: eng
- to_agent: cursor
- to_model: opus5
- kind: integration
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I
- depends_on: ST09-A,ST09-B,ST09-C,ST09-D,ST09-E
- revision: 14b6527
- generation: 3
- plan_revision: 7a31fc666d06358be43dc190abd1e3817b27027a
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-04 08:24 -- codex/gpt-5

Continue ST09-I from the documented G2 single-box handoff in /tmp/elfin-st09-converge-i: test and commit detector instrumentation, rebuild install-st09, run G2 run4, add 1-box verdict support, pass G2, then proceed to G3 M3 under the existing acceptance contract.

## Open

- Continue ST09-I from the documented G2 single-box handoff in /tmp/elfin-st09-converge-i: test and commit detector instrumentation, rebuild install-st09, run G2 run4, add 1-box verdict support, pass G2, then proceed to G3 M3 under the existing acceptance contract.

## Reply -- reviews/codex -- 2026-10-04 08:25 -- codex/gpt-5

User-directed handoff from claude-owned generation 2 to Cursor generation 3. Minimal entry set: plan docs/plans/st09_i_finish_execution_20261004.md, worktree handoff /tmp/elfin-st09-converge-i/docs/agents/eng/2026-10-04_0835_st09-i-finish-g2-handoff.md, S5 summary /tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/SUMMARY.md, and run3 manifest /tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run3_20261004_014448/failure_manifest.json. Current candidate: /tmp/elfin-st09-converge-i HEAD 14b6527; only dirty file should be src/luggage_perception/scripts/luggage_detector_node.py instrumentation, untested/uncommitted. Strict next order: run src/luggage_perception/test for instrumentation, commit it, rebuild install-st09 from clean env, run G2 run4 with scripts/st09_i/s5_m3_run.sh --n 1 --sequence carryon, read pick_authorization.detect_reason, add one-box verdict support before claiming G2, then pass G2 before G3. Do not change support thresholds to force green; diagnose exact-stamp support join miss versus side-coverage failure.

## Claim -- eng/cursor -- 2026-10-04 08:51 -- cursor/opus5

- started_at: 2026-10-04T08:51:10+08:00
- claimed_generation: 3
- claimed_plan_revision: 7a31fc666d06358be43dc190abd1e3817b27027a
- claimed_dependencies: ST09-A=2,ST09-B=2,ST09-C=2,ST09-D=2,ST09-E=2

## Reply -- eng/cursor -- 2026-10-04 10:36 -- cursor/grok-4.7

Run4 stays the frozen failure baseline at `b269fc7`: `CARGO_NOT_READY` from the untextured suitcase visual, not a physics-loop failure. That evidence directory is unchanged except for `baseline_freeze.json`. G3 was not started.

Sized pickup visuals now use a textured `suitcase.dae` (PNG bound, `Z_UP`, vertices scaled to the catalog size). Collision stays the scaled STL. Perception-only rehearsal on carryon passed at confidence 0.2: YOLO prompt `box` at 0.281, instance mask 22016 nonzero pixels, cargo cloud 6188 finite points.

One-box formal judgment now accepts `box_count=1` and expects 0 revision handoffs. It no longer rewrites that workload as a 2-box `not_evaluated`.

G2 run5 cleared cargo and DetectLuggage (`height_valid=True`, `sides=1.0`, `raw=hit`) and then died `BUILD_FAILED` because `/validate_route_v2` was not in `sim_world.launch.py`. The node is now on the motion chain. run5b and run5c reached DetectLuggage and stopped at `DETECT_FULL_GEOMETRY_REQUIRED`: `support=n/a`, `sides=None`, `raw=hit`, `height_valid=False`. That is not a side-coverage fraction and not a raw-depth join miss. Support thresholds were not changed. G2 is not passed, so G3 was not run.

## Reply -- eng/cursor -- 2026-10-04 10:56 -- cursor/grok-4.7

Dirty work is now five commits on `integration/st09-converge-i-prep`: `b55d2db` textured visuals, `c172052` 0.66 m platform and pose scene hash, `9a2b9ac` one-box verdict, `63292c7` `validate_route_v2`, `a00f36a` support reason on the DetectLuggage message. The sim atlas grid is still stamped `fb0dfdc1`; it was not rebuilt.

`support=n/a` was the service reading `PipelineResult.reason`, which does not exist. A measured frame has `sides=1.0` and `support=ok` with `support_input_points=14400`. A `hold_track` frame does not call the estimator (`sides=None`, no support input count) and the named reason is `DETECT_SUPPORT_STAMP_MISMATCH` even when raw depth lookup is `hit`.

run6 still ends `DETECT_FULL_GEOMETRY_REQUIRED` on that hold_track reason. Detect-stage replay is `capture_complete=true`. Pick/place did not finish. G3 was not run.

