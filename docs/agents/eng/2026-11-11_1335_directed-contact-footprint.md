# 2026-11-11 -- Actual directed contact-footprint prerequisite

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-1-DOMAIN
- base_revision: 68999eb3
- started_at: 2026-11-11T10:50:14+08:00

## Summary

Add the necessary whole-footprint support check for an actual world-frame
suction_contact_frame, including projection onto a tilted observed top plane.
It does not certify surface quality or finish the coupled grasp provider.

## Requirement

Use the matching physical contact model and its existing margin. Preserve the
proposed directed pose exactly. Unknown interior holes, concave boundary notches
and partial cell overlaps reject. No new observation/inference thresholds.

## Changed

A convex quadrilateral/grid separating-axis check handles actual 3D rectangle
projection. The contact adapter validates rigid transforms and physical-model
identity, expands margins in contact XY before projection and rejects a
numerically degenerate projection. Existing planar rectangle checker and legacy
quality behavior remain unchanged. Architecture documentation explicitly says
that projection alone cannot establish contact height or normal alignment.

## Verification

120 focused tests passed, one existing optional latency benchmark skipped.
Tests exercise eccentric offsets, directed non-square rotations, exact boundary
and 1 mm overhang, interior holes, edge notches, tilted footprint projection,
proper world-coordinate transforms and malformed/model-mismatched inputs.
Existing planar checker agrees at six directed angles and four positions each.
No physical seal, fusion, latency or deployment success-rate claim.

## Result

Necessary geometric prerequisite committed at `f63baa53`. ST-1-DOMAIN remains open; candidate-
specific surface quality, raw-observation fusion and production consumption are
still required. A positive projected coverage result is never execution permission.

## Pointers

- `docs/agents/discuss/2026-11-11_1049_joint-grasp-top-domain.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/contact_pose_02/`
- `src/luggage_perception/luggage_perception/observed_contact_footprint.py`
- `docs/architecture/sensor_data_pipeline.md`
