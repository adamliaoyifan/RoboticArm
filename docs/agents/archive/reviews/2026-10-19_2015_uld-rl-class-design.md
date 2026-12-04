# 2026-10-19 -- ULD RL classes and state ownership

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Expanded the user-approved six-down-face / geometric-GT-to-occ interface
direction into a class design: four container/occupancy components and six
candidate/validation/workload/environment/policy/trainer components. Defined
typed immutable records, trainer versus inference entrypoints, a pure reward
function and optional motion protocol, configuration lifecycle, and unique
ownership of world/map/episode/optimizer state.

Documented versioned candidate actions, STOP handling, truncation bootstrap,
GT/observation boundaries, quantized support uncertainty, multienv GAE and
checkpoint compatibility requirements. These are proposed APIs, not existing
implementations or measured readiness. Only design documents changed; no
training, simulation, runtime code or M1 modifications. Numerical gates and
the execution plan remain future work.

## Pointers

- `research/step-bpp-topk/docs/topk/ULD_RL_CLASS_DESIGN.md`
- `research/step-bpp-topk/docs/topk/ULD_RL_INTERFACE_PROPOSAL.md`
- `docs/architecture/frame_contracts.md`
- `docs/architecture/perception_architecture.md`
- `research/step-bpp-topk/topk/contracts/observation.py`
