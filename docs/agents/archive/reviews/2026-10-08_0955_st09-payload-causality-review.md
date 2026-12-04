# 2026-10-08 -- Simulation payload causality

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Discussion based on user-reported offline analysis, not a source or evidence audit. No simulation, code change or experiment dispatch.

Distinguish planning payload geometry, simulator pose-following attachment, and physical dynamic coupling. An 8 kg SDF model plus vacuum attached state does not establish force transmission into the arm. Inspect effective spawned gravity/inertia and attachment implementation first: physical constraint, contact, wrench, or pose/velocity teleportation. Distinguish observed tracking from dynamic fidelity.

The assertion that only loaded segments lag is correlation: a loaded traverse tracks adequately, and direction/posture/time profile differ. The low-speed plateau is a measured phenomenon, not proof of a servo rate cap, friction, load saturation or absence of effort limits. Inspect effective simulator command implementation and parameter lookup; the 0.1 log versus 0.8 YAML discrepancy should be explained without tuning. A fitted gain-times-update-rate relationship is a hypothesis, not source evidence.

Before motion experiments, establish this force path and command path from installed sources/configuration and effective runtime artifacts. If no physical payload coupling exists, a loaded/unloaded comparison mainly tests collision, attachment and software side effects, not payload weight.

If needed afterwards, a complete load-by-direction 2x2 diagnostic (loaded/unloaded, forward/reverse) is more interpretable than three cells. Use the same joint path with correctly reversed time parameterization, identical mass/attachment for loaded cells, matched starts, same effective scene and gains, and certified reset motions. Preserve each direction's results separately; one sample per cell is descriptive, not a causal reliability claim. Do not require this experiment before the source audit identifies what it can distinguish.

Product simulation must retain payload geometry and attachment/load-state transitions; unloaded motion is a diagnostic control, not placement acceptance. Hardware dynamic fidelity is not required to continue software-flow validation, but measured tracking deviations cannot be ignored by collision certification. Any alternate kinematic-only simulator profile would need explicit separate scope and cannot silently replace the current deployment rehearsal.

## Pointers

- `docs/agents/eng/2026-10-08_1005_joint2-tracking-offline.md`
- `docs/agents/reviews/2026-10-08_0940_st09-joint2-tracking-priority.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_reference_capture02/joint2_tracking/`
- Reported analysis commit: `29078e5`.
