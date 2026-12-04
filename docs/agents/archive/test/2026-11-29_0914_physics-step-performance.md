# 2026-11-29 -- Physics-step performance experiment

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PHYSICS-STEP-PERFORMANCE-20261129
- subtask: COMPARE
- revision: 8e34ab32b9f22d95915218072707fdb0987fcf80

## Summary

User-requested1/5/10ms comparison. Frozen product unchanged; new plan6a118d2b and passive tools4e42dcb5 are isolated on eval/physics-step-performance-20261129. Original capacity campaign remains paused.

## Commands

- Existing frozen run.sh → simulation.py through unchanged run_frozen_case.py; exact argv in contract_g1/contract.json.
- run_physics_step_eval.py --contract contract_g1/contract.json --output queue01.
- Four real reducer CLI controls: healthy,wrongstep,shortresources,missingstats PASS.

## Evidence

- docs/status/evidence/physics_step_performance/20261129/controls01/results.json
- docs/status/evidence/physics_step_performance/20261129/preflight_identity01.json
- docs/status/evidence/physics_step_performance/20261129/contract_g1/contract.json

## Result

Complete: all nine alternating surveys and three complete single-box cycles PASS. Final survey CPU medians1/5/10ms8.690721/4.058698/3.502641 cores-equivalent per simsecond;5/10ms reductions53.3%/59.7%. Different selected trajectories prevent a causal whole-cycle speedup claim. Capacity remains paused.

## Pointers

- docs/agents/discuss/2026-11-29_0910_physics-step-performance.md
- build/agent-worktrees/physics-step-performance-20261129/docs/plans/PHYSICS_STEP_PERFORMANCE_20261129.md

## Checkpoint -- 2026-11-29 09:30 -- codex/gpt-6

All9 alternating entry-survey cases PASS with full capture/reference/no residuals, actual1/5/10ms confirmed from iterations/simtime, resource sample minima satisfied. Three-case medians: treeCPU/sim-second8.69072/4.05913/3.50257 (rounded), motion39.22/35.21/34.85s. Survey summary01 preserves exact values and full ranges. Single-cycle5ms now starting; full grasp/release and whole-box timing not yet evaluated.

## Continuation -- generation2 -- 2026-11-29 09:56 -- codex/gpt-6

Generation1 retained nine survey PASS,5ms full-cycle PASS and10ms prelaunch FREE_SPACE_REQUIREMENT. No product attempt at10ms occurred in g1;1ms unstarted. New committed plan50243609 freezes96GiB single-case hard collection cap plus unchanged20GiB cleanup reserve; minimum116GiB. Full sensor topics/windows/cache limits unchanged. contract_g2 has2597 matching input hashes, carries previous qualification records and runs only single_C_10ms then single_C_1ms via existing functional queue. Capacity campaign remains paused.

Correction to approximate09:30 checkpoint: exact treeCPU medians8.690721119/4.058697646/3.502640845 are in survey_summary01.json.

## Final -- 2026-11-29 10:33 -- codex/gpt-6

- Nine surveys:3 per step, all original capture/reference/cleanup gates PASS, measured step and sample minima PASS. Four CLI reducer controls PASS.
- Full cycles1/5/10ms: FULL_CYCLE_PASS1/1 each;1017.103/870.712/855.074s. Prepare668.773/678.330/674.589s; continue improvement531.353/519.983/523.879s.
- Selected carry leg durations134.305/19.470/19.422s; report describes full-cycle differences without attributing them solely to physics step.
- All2597 frozen input hashes PASS, product8e34ab32 clean. No rebuild/default changes. Final residuals0, clock publishers0, GPU compute empty.
- Original generation1 resource refusal remains preserved; generation2 prospective96GiB single-case cap/116GiB startup gate completed both remaining cases without changing capture limits or deleting evidence.
- Evidence: docs/status/evidence/physics_step_performance/20261129/REPORT.md and result.json. Tool4e42dcb5 and continuation plan50243609 committed in isolated benchmark worktree.
- Untested: long/mixed sequences, same-trajectory precision/performance, population reliability and capacity improvement. Original M6/M7 goal stays paused.
