# Development line integration — 2026-11-26

User target: refactor/packing-call-route-consolidation-20261116, not master.
Base 839be1a3dc3da8aba8cbe15a1698366185ca2890. Same Codex owns engineering/review/test.

## Scope

Merge research/uld-curobo-cpu-benchmark-g1 (1482dc93) into an isolated integration branch from current HEAD. Resolve only integration conflicts, retaining current production modules and source/evidence provenance. Other two research worktrees are predecessors/patch-equivalent; do not import their dirty deletions. Port dry-run intent of 5b414cb2 to current hardware_pick interfaces. Historical occ-compare-g3 remains request_changes; occ-freespace-s3 remains a separate archive/tool review, not silently imported. Already-merged and patch-equivalent view recovery need no duplicate merge. Preserve every pre-existing dirty file in primary and all satellite worktrees.

## Acceptance and procedure

- Read-only preflight: record revisions, diff inventory, dirty file hashes; merge in isolated worktree; no master changes, no force reset, no source worktree cleanup.
- Research: ROS Humble, /tmp/uld-upper-python/bin/python, ELFIN_E2E_ROOT=/home/adamliao/work/elfin_e2e; run `python -m unittest discover -s research/uld_upper_layer/tests -v` once after integration. Expected all collected tests pass with zero errors/failures/skips (prior inventory 296, report exact new count). This is deterministic compatibility coverage, not a reliability or GPU/performance measurement.
- Hardware driver: demonstrate pre-fix motion-side effect using focused behavioral tests, retain failing log. Exercise dry-run/default-observe and dry-run/current/skip-observe, failed detection, normal observe positive control, detection adapter conversion and candidate trace metrics. Mock external transports, not driver decisions. Dry-run must issue zero movement and vacuum calls, not require movement services; detection failure must propagate as a non-success result. Normal invocation retains observe behavior. All final tests must pass; preserve every attempt, no retry-until-green.
- Run existing pick session and hardware launch tests plus new driver behavioral tests; record collection IDs, output and status. Update nearest README in same change. No physical execution or scored simulation for this integration.
- Git diff --check passes; research changes remain research-scoped; no unrelated source deletions; compare primary dirty hashes before/after excluding task-owned mailbox/notes. Fast-forward development line only after verification. Master SHA unchanged. Archive plan, logs, merge resolution, exact final revisions, dirty preservation report under docs/status/evidence/development_line_integration/20261126.
- Historical live evidence keeps its original revision; new development HEAD is not relabeled as live-tested.

## Failure artifacts

For merge conflicts retain paths and chosen resolution; for offline failures retain exact command/environment, full traceback/test ID and revision before fix. New attempt only follows a concrete code/environment correction. No simulation, sensor window or scoring budget is involved. Max retained diagnostic size 100 MiB, excluding pre-existing evidence; no deletion of original evidence.
