# GEN5 read-only O/RGB-D final qualification — three-box scoped pass, capacity engineering-preempted

Owner test/claude/glm-5.3 (cli claude-code), plan
`docs/plans/FINAL_QUALIFICATION_G5_20261119.md` at plan revision
`3a49e1f28c2d6f64806d1917c4b540a7bcb26f8d` (== campaign HEAD), engineering
prerequisite FINAL-QUALIFICATION-REPAIR closed pass at `ecf5dad0`, product
repair `3866a2f7`, sources/inputs bound by engineering build06/manifest.json.
Claimed `Q-20261119-1` at 2026-11-19T01:12:04+08:00 after the GEN4 StopAck.

Final scoped verdict:

- **CP0–CP5: pass.**
- **CP6 three-box: pass, scoped 3/3.** Finite functional completeness only;
  population reliability has no estimate.
- **CP7 capacity: not_evaluated — engineering preempted.** Seed0 attempt01
  was interrupted by an authorized engineering stop after three completed
  boxes (preserved, never scored as a capacity verdict); attempt02 (forbidden
  retry by the prior evaluator session) is void and started zero nodes;
  seeds1/2 were never started.
- **Whole project: incomplete** (frame migration27 pending, hardware executor
  standing debt). No historical verdict changed; GEN4 remains FAIL_INCOMPLETE.

This closure was administrative only: no simulation, build, rehearsal, test
or source/tool/config/install modification was performed. All numbers below
come from the preserved checkpoint artifacts in this directory.

## Checkpoint ledger

| CP | Verdict | Gate evidence | Key facts |
|---|---|---|---|
| CP0 input freeze | PASS | `cp0/gates.json` | HEAD 3a49e1f2; src keyset 2275/2275 byte-match vs build06; dirty rows 106/106 no drift (3 tracked deltas all attributed); residual sim 0; 812GiB free ≥148. Inputs frozen in `cp0/input_freeze.json` (scripts/production 33, rules 11, profile, DEPS/DEPLOYED.json, workloads 4 files ×3); dirty bytes archived `cp0/dirty_bytes` (53 files). |
| CP1 build+install | PASS | `cp1_gates.json` | build passed exit0, concurrent_changes=[], keyset 2275 == build06 bytes; install 273/273 identities == E/install_build06.json; 12/12 retired IDLs zero install hits; hardware executor origin + gz_ros2_control plugin identity pass; 3 show-args exit0. |
| CP2 offline | PASS | `cp2 = offline/identity_verification01.json`, `root_cp2_metadata_recheck/*` | collect 557 == expected parent set exactly; single execute: 557 passed + 153 subtests, junit failures/errors/skips 0/0/0, executed == expected == collected; 26.03s << 1200s. Exit-code metadata: see CP2 exit-code section below. |
| CP3 native reuse | PASS | `native/cp3_gates.json` | native3 binaries 3/3 + observer byte-identical; fixture/consumer sources == 2275/2275; shared-lib dependency identity 323 resolved / 0 not found; 88 archived CDR hash-match; request/response 44/44 join; teardown 0/0/0; evidence_reused=true new_runs=0. |
| CP4 frame+routes | PASS | `cp4_gates.json` | baseline 50/50 exit0; migration exit2 expected debt, 27 pending rows digest-identical to engineering migration01, no receipt refresh; audit27 read (F27 unadopted, outside direct-observer O route); call-route audit exit0, 333 edges == engineering. |
| CP5 rehearsal | PASS | `cp5_gates.json` | STARTUP_READY attempt01 33.63s exit0, scored_units=0; typed controllers active (JSB+JTC); 603 joint samples; 3 mapped control libraries == installed; effective gain 0.1; owned teardown, residuals 0. Clock-unit note: `clock_last_sim_ns=6048000000` is **6.048 ROS seconds** (raw ns kept; divide by 1e9), not 6048 s as the 01:27 PROGRESS line said. |
| CP6 three-box | PASS (scoped 3/3) | `cp6_gates.json`, `timing-three-box.json` | see below |
| CP7 capacity | NOT_EVALUATED (engineering preempted) | `capacity-0-attempt01-interrupted/engineering_stop.json`, `STOP_CAPACITY.md` | see below |

## CP2 exit-code metadata (root-owned recheck)

The evaluator's `offline/execute01.log` wrapper had an escaping bug: the shell
wrote a literal `exit=$?`, so exit0 was only inferred from the summary + junit
(actual testcase observations remained valid within their scope). Per the
reviews 01:22:53 instruction, the evaluator did **not** overwrite execute01 or
relax the gate. Supervising reviews/codex performed one replacement offline
run in new files, recorded as their own: `root_cp2_metadata_recheck/
command_result.json` directly persists `subprocess.run(...).returncode == 0`,
argv, and monotonic start/end; `identity_verification.json` confirms 557/557
expected IDs with zero failure/error/skip elements (elapsed 26.80s). This is a
second offline execution owned by reviews/codex — not another scored product
run and not a Claude-owned run — and it completed before product scoring. The
missing-exit evidence concern is closed; original execute01 unchanged.

## CP6 three-box (scoped pass 3/3)

Fresh world, frozen artifact, one campaign (`three-box/`, 1.2GiB). Driver
outcome THREE_BOX_PASS exit0:

- Boxes 3/3 success — plan digests `d06709704d4ff20ab…`, `a147cbf6203caa41…`,
  `d9d1f4b50c842191…`; map revisions 171/284/452.
- 14/14 stages pass (readiness → box3_execute); capture_complete true;
  replay_possible true; residuals [].
- Observer rings box2/box3/failure-ring complete, 0 dropped, 10s windows.
- Frozen diagnostic `timing_report.py` exit0, missing=[]: 24 FJT goals,
  143 native boundary records, 3 preparation records; raw joint travel
  J1 21.76 / J2 8.63 / J3 22.68 / J4 21.53 / J5 26.81 / **J6 33.66 rad**.

Timing facts (`root_three_box_timing_analysis.json`, `timing-three-box.json`,
plus reviews' passive reads in `REVIEW_NOTES.md`):

- Carry planned vs dispatch-to-terminal host seconds: 73.895/73.957,
  19.942/20.021, 57.998/62.412; sampled ROS/host RTF 0.9996, 0.9995, 0.9303 —
  matching nominal duration for boxes 1–2 and slower simulation progress for
  box 3, without isolating a hardware/resource cause.
- Carry checked vertices 13/9/14; per-box carry J6 travel 10.835/2.617/3.976
  rad — J6 alone does not explain every case; all-joint travel retained in
  `timing-three-box.json`.
- Distinct mechanisms, not to be conflated: box1 carry connection search
  39.164s vs time-parameterization 0.167s. `polyline_timing.py` intentionally
  retains checked corners with zero velocity/acceleration at vertices to keep
  quintic interpolation on certified straight segments — source-established,
  not an obsolete workaround.
- Run ledger reconciles 788.899s wall = 763.997s assigned union + 24.902s
  unassigned; nested stage durations are not additive. No timeout occurred in
  the three-box sample; no historical-timeout claim is made.

Scope: finite functional completeness. `diagnose_packing.py` against its own
frozen runtime archive applies only to these 3 successful units; this is not a
capacity or reliability estimate.

## CP7 capacity — engineering preemption, not a product failure

Seed0 (frozen workload-0/profile.yaml, box-count 30, 27000s driver budget,
900s/box diagnostic watchdog) started serially in a fresh world at 01:41–01:48
+08:00 (`capacity-0-attempt01-interrupted/`, 664MiB). Three boxes completed —
all pass, 14 stages pass — and box4's `return_pick` stage was running normally
when the authorized stop arrived.

**Original stop (authoritative):** `engineering_stop.json` — owner
**reviews/codex/gpt-6**, at 2026-11-19T01:56:31.967322+08:00, reason
**REFERENCE_CAPTURE_LIFETIME_AND_COVERAGE_UNQUALIFIED**, action "SIGINT owned
runner after completed third box, empty-payload boundary and >=5s postwindow",
runner_pid 1690936, completed_boxes 3, last_execution COMPLETE,
may_have_payload false, motion_owned false, product_failure_observed false,
capacity_verdict **not_evaluated_engineering_preempted**.

Cause (source-established, from `STOP_CAPACITY.md`/`REVIEW_NOTES.md`):
`physics_reference.py` has fixed 3600s reference lifetime, 300 pose samples and
256 contact-pair/phase keys, while a long sequence permits 27000s and 30
boxes; `simulation.py` does not check the reference summary or a premature
reference exit when deciding capture completeness. The three-box run is valid
within those bounds; long-run coverage is unqualified. This is an engineering
preemption for capture protocol — not a product execution failure, not a
physical capacity stop, and **not a harness signal leak**.

At stop the owned teardown was graceful (stop_sim owned pgid 1691037),
sensor_window bag present, residuals 0; reference capture preserved (193
files); metrics health clean (errors [], 3 control libraries hashed == CP5).
Post-stop monitor handling (`root_monitor_wakeup_after_stop.json`) SIGTERM'd
the monitor sleep only — product_processes_signalled 0. Seeds1/2 were never
started (`capacity-1/`, `capacity-2/` remain empty).

### Stop-narrative correction (prospective; originals preserved)

The interrupted evaluator session wrote
`capacity-0-attempt01-interrupted/INTERRUPTION_RECORD.json` and the 01:58
PROGRESS entry attributing the SIGINT to an "evaluator-harness monitoring-poll
signal leak". That speculation is unsupported and withdrawn: the session had
not read the authoritative STOP when it wrote this. The original bytes are
preserved verbatim; the correction is recorded prospectively in
`INTERRUPTION_RECORD_CLARIFICATION.json`, the PROGRESS closure entries, this
report and the thread StopAck.

### Forbidden retry (void, zero nodes)

The same prior evaluator session then relaunched seed0 as attempt02 without
reading the STOP. `scripts/production/simulation.py` requires a new evidence
directory (`mkdir(exist_ok=False)`) and rejected the pre-existing
`capacity-0/` path with `FileExistsError` before any manifest or node creation
(`logs/cp7_capacity0_attempt02.log`; detached pid 1701046 exited immediately).
**Zero nodes and zero product processes were started.** reviews/codex then
terminated that evaluator CLI only — `evaluator_stop_enforcement.json`,
2026-11-18T18:04:16Z (02:04:16+08:00): "No second simulation started … No
product process signalled in this action." No further renames were performed:
`capacity-0/` (empty, the rejected footprint) and
`capacity-0-attempt01-interrupted/` (authoritative stopped run) are kept
exactly as they now stand. Attempt02 is void and consumes nothing; no retry of
seed0 will occur under this identity.

## Freeze integrity at closure

`closure/freeze_recheck.json` (read-only recheck, 2026-11-19T02:08+08:00):

- src keyset **2275/2275 byte-match** vs CP0 snapshot (== build06), zero
  mismatch, zero missing.
- Frozen inputs unchanged: scripts/production 33/33, cursor rules 11/11,
  workload-0/1/2 12/12 files, PROFILE and DEPS/DEPLOYED.json hashes match;
  deps dist-infos 22/22 present.
- git dirty rows 106 == CP0 baseline (docs/agents lifecycle drift only).
- Residual sim/driver processes **0**; free 810GiB.

The certified implementation was never modified; the read-only evaluator
contract held for all reached checkpoints.

## Ownership and execution counts

| Execution | Owner | Count/scored units |
|---|---|---|
| CP1 build, CP2 collect+execute01, CP3 reuse verification, CP4 suites, CP5 rehearsal, CP6 three-box, CP7 seed0 attempt01 | test/claude/glm-5.3 | scored product units: CP6 3 boxes; capacity 0 scored (preempted before scoring) |
| CP2 replacement offline run | reviews/codex/gpt-6 | 1 offline execution, 0 product units (`root_cp2_metadata_recheck/`) |
| Engineering stop SIGINT | reviews/codex/gpt-6 | 1 signal to owned runner pid1690936 at safe boundary |
| Evaluator CLI termination | reviews/codex/gpt-6 | 1 CLI only; 0 product processes |
| capacity-0 attempt02 | void (prior evaluator session) | 0 nodes started (pre-start rejection) |

## Maintainer next

Engineering must qualify all child collector lifetimes/bounds and error
propagation (physics_reference.py and simulation.py capture-completeness
decision), freeze a new generation, and only then resume the approved plan.
The GEN5 thread Result is blocked/incomplete with StopAck recorded so
engineering may change the frozen artifact. Evidence: this directory
(17088 files + the manifest itself, 2.1GiB, `ARTIFACT_MANIFEST.sha256`).
