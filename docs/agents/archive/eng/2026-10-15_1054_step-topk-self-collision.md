# 2026-10-15 -- Self-collision handoff

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open

## Summary

Robot tooling-vs-arm self-collision is implemented and committed on
`research/dual-sim-topk-g1` at `0e3bf90`, and the replanned RETURN was
slowed to 0.3x velocity limits after Isaac lagged the fast RETURN by 0.50 rad.
The clean `scripts/topk/commands.sh` rerun at that commit was interrupted
before it wrote output. Pre-retime smoke, demo, and negative-control reports
still stand for `528374b`. The eval report does not: it records commit
`16375eb`. Resume from `PROGRESS.md`.

## Pointers

- `research/step-bpp-topk/PROGRESS.md`
- `docs/status/evidence/step_topk/2026-10-15_self_collision/PROGRESS.md`
- `research/step-bpp-topk` commit `0e3bf90`
