# 2026-11-29 -- CPU trajectory backend experiments

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: TRAJECTORY-BACKENDS-20261129
- subtask: IMPLEMENT
- base_revision: a26af09945fd1171a152b5e78badbe55c3f9fd2f
- started_at: 2026-11-29T21:22:10+08:00
- completed_at: n/a

## Summary

First isolated CPU-backend component committed and verified; full task blocked at approved live baseline disk gate. No performance or capacity claim.

## Requirement

Implement user-approved trajectory-only plan, retain placement/safety/default backend; complete cleaned baseline closure before scored algorithm comparison, then session reuse, soft aperture guidance, Thunder and whole-chain evaluation.

## Changed

- Worktree build/agent-worktrees/retire-segmented-routing-20261129 on feat/trajectory-backend-experiments-20261129.
- Native connection_search module, opt-in backend/direct-check/seed parameters and diagnostics; unchanged default legacy path.
- Installed native control runner and behavior tests; implementation8808487e, report43666ad3.

## Verification

- scripts/production/build.sh --evidence /home/adamliao/work/elfin_humble_ws/docs/status/evidence/trajectory_backend_experiments/20261129/build03:17 packages pass.
- scripts/production/run.sh python3 scripts/production/connection_backend_controls.py --evidence /home/adamliao/work/elfin_humble_ws/docs/status/evidence/trajectory_backend_experiments/20261129/controls03 --seeds 0 1 2 3 4 5 6 7 8 9:1200 native controls pass, zero failures. Original earlier entry/expectation failures preserved.
- scripts/production/run.sh python3 scripts/production/check_install.py --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/trajectory_backend_experiments/20261129/install_check03.json:345 checks pass.
- Historical native input census:216 request/response pairs with validated model/scene/content hashes; empty return samples not established.
- not run: cleaned baseline/live and scored performance;122.701GiB available versus148GiB required. No sim launched, no historical evidence deleted.

## Result

Blocked, not complete. V3/session resource ownership, graph reuse, soft aperture guidance, Thunder, real A/B and complete-operation closure remain unimplemented or unevaluated. Resume baseline qualification once the approved storage precondition holds. Default remains legacy; no push.

## Pointers

- docs/agents/discuss/2026-11-29_2122_trajectory-backend-experiments.md
- build/agent-worktrees/retire-segmented-routing-20261129/docs/status/TRAJECTORY_BACKEND_EXPERIMENTS_20261129.md
- docs/status/evidence/trajectory_backend_experiments/20261129/
