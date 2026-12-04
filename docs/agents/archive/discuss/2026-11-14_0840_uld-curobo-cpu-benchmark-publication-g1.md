# 2026-11-14 -- ULD cuRobo CPU benchmark plan publication G1

- status: superseded
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: ULD-CUROBO-CPU-BENCHMARK-20261114
- subtask: PLAN-PUBLICATION
- depends_on: none
- revision: d4c88854384d1c849635636e2fc47d2e15e1b92d
- generation: 1
- plan_revision: d4c88854384d1c849635636e2fc47d2e15e1b92d
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 08:40 -- codex/gpt-6

Source user intent is the five-step handoff in this session. New branch research/uld-curobo-cpu-benchmark-g1 from d4c88854384d1c849635636e2fc47d2e15e1b92d; source worktree deletion must remain untouched. Fetch origin; use master containing both fetched remote and local master (63dba44c691759a5295d53acf3ec3b822380d13f; origin/master 4f7f7b2045a093a189fdaa72cb6854003ecb6ead). Preserve existing adapter, no product edits. Deliver docs/plans/ULD_CUROBO_CPU_BENCHMARK_G1.md preserving original workloads, 30s budget, P95/P99 thresholds, statistics and evidence contract. Original complete plan is absent from handoff and must be recovered or supplied before claiming it preserved. Acceptance: 296 research tests, zero failures/errors/skips in ROS Humble /tmp/uld-upper-python with ELFIN_E2E_ROOT=/home/adamliao/work/elfin_e2e; git diff --check and agent contract; only scoped documentation staged; origin branch upstream configured and remote SHA equals local. Primary-only evidence under docs/status/evidence/uld_upper_layer_v1/curobo_cpu_benchmark_publication_g1/. No simulator, GPU smoke or performance test. Failures preserve full unit log before any repair/rerun; no testing of performance claims.

## Pointers

- `docs/plans/ULD_CUROBO_CPU_BENCHMARK_G1.md`

## Open

- User-authorized isolated worktree publication: preserve old deletion, rebase GPU adapter onto master containing local and remote HEADs, save prior complete CPU/GPU benchmark plan, run research unit suite without new failures, commit scoped plan and role note, push named branch and verify remote SHA. No performance runs.

## Claim -- eng/codex -- 2026-11-14 08:40 -- codex/gpt-6

- started_at: 2026-11-14T08:40:14+08:00
- claimed_generation: 1
- claimed_plan_revision: d4c88854384d1c849635636e2fc47d2e15e1b92d
- claimed_dependencies: none

## Superseded -- reviews/codex -- 2026-11-14 08:43 -- codex/gpt-6

- transitioned_at: 2026-11-14T08:43:39+08:00
- old_generation: 1
- replacement: 2026-11-14_0843_uld-curobo-cpu-benchmark-publication-g2.md
- reason: User authorizes new draft after original plan search failed.

