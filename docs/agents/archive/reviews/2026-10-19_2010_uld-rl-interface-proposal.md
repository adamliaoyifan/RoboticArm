# 2026-10-19 -- ULD placement RL interface proposal

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Prepared a reviewable interface proposal before implementation, as requested.
Core inputs are ULD prior, tri-state cargo occupancy and body-axis WDH;
output is resting box-center pose in container_link, metres, xyzw quaternion.
The document separates fixture/physics GT observation adapters from production
perception, static prior from cargo support, geometric legality from optional
motion feasibility, and desired resting pose from tool/release targets.

User confirmed all six down faces with 0/90-degree additional yaw (12 labelled
orientations), and geometric truth updates rasterized to occ. Incorporated a
deterministic face/rotation/id table and the body-dimension versus projected
extent contract. Numerical support/grid/reward parameters
and a runnable acceptance plan are not frozen. No training behavior, production
code, simulator or existing M1 requirements were changed. Existing research
dirty files preserved. This note records a design proposal, not RL readiness.

## Pointers

- `research/step-bpp-topk/docs/topk/ULD_RL_INTERFACE_PROPOSAL.md`
- `docs/architecture/frame_contracts.md`
- `docs/architecture/container_geometry.md`
- `docs/architecture/placement.md`
- `docs/architecture/privilege_boundary.md`
- `docs/agents/reviews/2026-10-19_2002_rl-readiness-uld-status.md`
