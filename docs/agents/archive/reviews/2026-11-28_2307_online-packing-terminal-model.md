# 2026-11-28 -- Terminal problem definition for online robotic ULD packing

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User proposes online cuboid packing with six orthogonal dimension permutations,
containment/nonoverlap and robot loaded insertion/unloaded exit constraints.
This review supplements the mathematical setting; it does not enable six-axis
reorientation in the current production code or change any margin/support policy.

## Definitions and missing constraints

- A rectangular research domain may precede sloped-hull optimization. On the
  actual cell use a subset of the authoritative seven-face interior and retain
  actual walls/structure in collision checking. Do not use the enclosing cuboid
  as if its sloped-corner volume were available. Report rectangular-domain and
  full-hull utilization with separate denominators.
- Suitcase inch labels define workload classes, not exact measured online geometry.
  Production consumes current measured dimensions/pose, qualified contact faces,
  actual scene transform, joints, model and tool state. Future sequence stays with
  evaluator. Nominal catalog dimensions are legitimate declared ideal-study inputs,
  not replacement live perception.
- Six dimension permutations differ from 24 axis-aligned orientations of a labeled
  rigid box. Handles, wheels and suction faces break geometric symmetries. Represent
  a geometry orientation plus explicit physical rotation/grasp; deduplicate only
  true symmetries. Current documented production explores horizontal orientations;
  adding vertical-face changes requires new grasp/reorientation/support validation.
- Add known physical support and stable release, not merely nonoverlap. Contact is
  allowed where intended; interior penetration is not. Center-of-mass projection
  and support polygon are a simplified static condition, not proof against sliding,
  deformation or cumulative crush. Support/load/material assumptions must be explicit.
- Add grasp seal/contact footprint, attachment wrench and robot payload capability,
  joint limits/self collision and timed motion limits. Unknown mass/friction should
  remain missing inputs or declared research assumptions, not fabricated estimates.
- Fixed-grasp transport requires one consistent box-to-tool transform from pickup
  through release. Six packing orientations are not necessarily attainable with the
  available measured grasp. Regrasp/reorientation needs an explicit authorized mode.
- Plan start alignment, pickup approach/contact/lift, loaded aperture transport,
  release and unloaded retreat/return. Check continuous sweeps with appropriate
  interpolation semantics; endpoints alone do not suffice. Robot may stay outside
  the hull while reaching in; only the placed box must lie wholly inside it.
- Carry and release have conservative geometry; settled support/static occupancy
  have their respective qualified geometry. Do not double inflate. Uncertainty
  bounds and allowed contacts must be named per phase. Unknown remains unavailable
  absent authorized evidence; actual post-release evidence updates next-box state.
- Output target container-frame pose with a defined frame/origin and achievable
  tolerance, distinct from measured settled pose. Also emit selected grasp/full
  operation plan or a refusal with its bounded scope. Physical completion, not plan
  creation, increments loaded count.
- Fix arrival order, buffer/reordering/regrasp policies, irrevocable placement,
  skip-vs-stop rule, finite test workload, compute limits and stop classifications.
  No finite timeout establishes physical fullness.
- Count and volume objectives can conflict for heterogeneous inputs. Preserve user
  intent of achieved capacity under declared sequences; report count, loaded volume,
  utilization and wall-time/sim-time stage costs separately. Door access/fragmentation
  and future manipulation opportunity are useful heuristics, not guarantees for an
  unknown future box distribution.

## Recommended scope

First use current measured box only, fixed arrival order, no rearrangement/regrasp,
qualified rigid-box/support assumptions, a rectangular domain within the true hull,
and the subset of geometric orientations physically attainable under the grasp.
Keep full motion certification and current safety thresholds. Add additional
rotation modes and sloped-space packing as separately validated extensions.
Deployment load limits/center-of-gravity rules require actual specifications; no
new numeric threshold or certification claim is introduced here.

## Pointers

- `docs/architecture/placement.md`
- `docs/architecture/container_geometry.md`
- `docs/architecture/real_scenario.md`
- `docs/agents/reviews/2026-11-28_2250_joint-search-architecture-readiness.md`
- Stable robot-packable packing prior work: https://arxiv.org/abs/1812.04093
