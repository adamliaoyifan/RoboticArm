# 2026-11-11 -- Proposed observation-only top-domain inference boundary

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Discussion proposal responding to the user's constraint against target-driven
hardcoding and unavailable online priors. No numeric reconstruction policy or
execution admission is approved by this note. Existing code remains strict
observed support; no filling or production adoption is introduced.

Single-frame absent depth cannot distinguish sensor dropout from a physical
hole solely from coplanar neighbours. Bbox, fitted rectangle, catalog dimensions,
simulator truth and planned geometry are not evidence of a continuous top face.
Keep observed support, inferred support, contradictory observations and unknown
separate, including source acquisition identity and uncertainty.

Proposed next design: infer small internal gaps only for candidate generation;
prefer measured support and use additional actual observations to resolve the
selected footprint before execution. Repeated missing returns do not become
positive evidence. Multi-frame fusion requires a verified stationary object,
registration quality and a contradiction veto; RGB membership alone does not
prove planar material support. Acquisition of aligned RGB, depth bursts and
viewpoint changes is currently asked of the user, not presumed available.

Any future probabilistic execution admission requires an explicit user decision
on the continuous-top assumption and residual error budget. Calibrate geometric
bounds against independent sensor/material/distance/view-angle data, including
real holes, edges and negative cases. Measure false admission per complete
footprint, retention of valid footprints and not-evaluated strata; do not tune
for packing or routing success. No fixed millimetre/pixel threshold proposed.

## Pointers

- `docs/agents/discuss/2026-11-11_1049_joint-grasp-top-domain.md`
- `docs/architecture/real_scenario.md`
- `src/luggage_perception/luggage_perception/suction_top_domain.py`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/dropout_01/`
