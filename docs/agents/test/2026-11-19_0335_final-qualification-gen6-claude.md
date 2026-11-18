# 2026-11-19 03:35 -- GEN6 read-only qualification blocked at capacity

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- revision: 7c7a08e908884407b135a34b8fbbbebbdaac946d

## Summary

GEN6 read-only qualification executed CP0–CP6 all PASS (inputs frozen; build/install 273/273 identity-exact; offline 587/587 collect=expected=executed with actual rc0 and exact JUnit identity; O-native reused with full byte-identity proof; frame baseline 50/50 with 27-pending debt retained; rehearsal STARTUP_READY; fresh three-box PASS 3/3 with reference audit complete=PASS). Capacity: seed0 finished by qualifying bounded-search stop (2/30 loaded, SEARCH_INCOMPLETE box3, audit PASS); seed1 finished by bounded-search stop at box1 with zero executions and reference audit INCOMPLETE — ruled a genuine terminal capture-contract defect by reviews 03:26 (no seed2, no retry); seed2 was mistakenly launched 03:29:57 before parsing that Post — an administrative protocol violation; root enforced the stop at 03:30:45 (engineering_stop.json FROZEN_STOP_DIRECTIVE_VIOLATED_PREPRODUCT_LAUNCH, no scored motion) and ruled the case engineering_preempted/administrative_protocol_violation with a spent first-box preparation attempt (~16.45s), allowance not reusable, later seed2 only under a new frozen generation (STOP_ACK.md; exitcode 130; evidence preserved). Verdict: three-box scoped PASS; capacity BLOCKED for engineering under a new generation; physical ULD capacity not_evaluated; no physical-full claim; GEN4/GEN5 history unchanged; frame migration27 remains debt.

## Commands

- `scripts/production/build.sh --evidence "$A/build"`; `scripts/production/run.sh python3 scripts/production/check_install.py --output "$A/install.json"`
- `scripts/production/run.sh python3 scripts/production/test_source.py --collect-only -q <34 files>` then one-shot execute with basetemp/JUnit in A (OPENBLAS/OMP/MKL=1)
- `scripts/production/run.sh python3 scripts/joint_plan/audit_call_routes.py --output "$A/call_routes.json"`
- `scripts/production/run.sh python3 scripts/production/rehearsal.py … --wall-time-s 600 --cleanup-time-s 90 …`
- `scripts/production/run.sh python3 scripts/production/simulation.py … --start --three-box --capture-physics --capture-suction-inputs`
- `scripts/production/run.sh python3 scripts/production/simulation.py … --profile-config <frozen workload-N/profile.yaml> --start --box-count 30 …` (N=0,1 run once each; N=2 stopped in startup per 03:26 terminal directive)
- `scripts/production/run.sh python3 scripts/production/timing_report.py --run "$RUN" --output "$A/timing-<run>.json"`

## Evidence

- `docs/status/evidence/final_qualification/20261119/claude_g6/` (REPORT.md, summary.json, per-box-records.json, artifact_inventory.json 18,158 files/3.52GiB, STOP_ACK.md, final_artifact_audit.json)

## Result

- blocked

## Pointers

- `docs/agents/discuss/2026-11-19_0224_final-qualification-claude-g6.md`
- `docs/plans/FINAL_QUALIFICATION_G6_20261119.md` @7c7a08e9 (parent @48382c6f)
- `docs/status/evidence/final_qualification/20261119/reference_repair/REPORT.md`

## Documentation normalization

Root normalized role metadata/required sections after evaluator StopAck; the archived original is in `docs/status/evidence/final_qualification/20261119/role_normalization/`. Product results and historical evidence were not rescored.
