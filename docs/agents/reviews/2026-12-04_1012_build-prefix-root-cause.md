# 2026-12-04 -- Multiple build prefix root cause

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Current checkout is refactor/packing-call-route-consolidation-20261116. Production build.py explicitly writes build-production/install-production/log-production; run.sh and check_install.py still consume that prefix. Prefix introduction is commit 7db985cb (2026-11-12), pinning production installation and source/build parity. Ordinary log contains 121 build directories dated 2026-09-10 through 2026-11-11; log-production has 283 dated 2026-11-12 through 2026-11-22. Dates describe retained logs, not complete build history.

Historical s5_m3_run.sh (introduced 12c5eb60f, 2026-10-03) sources install-mo while taking semantic assets and driver from install-st09. install-st09/setup.bash records install as a parent overlay. Thus historic prefixes are coupled consumers, not independent interchangeable copies. The original creation command and expansion of mo are not established by this inspection.

Local staged layout documents and modified production README promise standard directories, but workspace_layout.py is absent here. It exists with corresponding build/run consumers in build/agent-worktrees/placement-policy-priority-20261203. This is a partial cross-worktree migration/documentation mismatch. Earlier conversational characterization of production as purely historical was too broad for this checkout.

build also contains registered agent worktrees, so it is not wholly disposable compilation output. No cleanup, build or runtime execution performed. Unifying current entrypoints and verifying a rebuilt prefix must precede retirement of old installations; historical replay consumers require explicit disposition.

## Pointers

- `scripts/production/build.py`
- `scripts/production/run.sh`
- `scripts/production/check_install.py`
- `scripts/st09_i/s5_m3_run.sh`
- `docs/architecture/workspace_layout.md`
- `build/agent-worktrees/placement-policy-priority-20261203/scripts/production/workspace_layout.py`
