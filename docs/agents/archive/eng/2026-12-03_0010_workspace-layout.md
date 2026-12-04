# 2026-12-03 -- Workspace layout separation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Committed a45f2ff2 on refactor/workspace-layout-20261203. Source ownership maps now distinguish luggage_planning algorithms from generated installations. New production build/run/check/replay paths share artifacts/production; maintained diagrams moved byte-identically to docs/diagrams. Dependency provisioning defaults to third_party/python/pydeps-frozen, with explicit historical wrapper compatibility. No planning algorithm or parameter change. Twenty focused controls passed; new-prefix full build and live run remain not_evaluated. Old installations and frozen dependency bytes remain untouched. Not merged into master or pushed; existing validated production installation has not switched.

## Pointers

- `build/agent-worktrees/joint-packing-baseline-20261128/docs/architecture/workspace_layout.md`
- `docs/status/evidence/workspace_layout/20261203/verification.json`
- `a45f2ff2`
