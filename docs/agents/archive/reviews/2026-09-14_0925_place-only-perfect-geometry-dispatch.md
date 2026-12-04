# 2026-09-14 -- Perfect-geometry place-only simulation dispatch

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Approved an isolated place-only simulation requested by the user. The arm and
box begin in a deterministic attached carry fixture, cargo 3D geometry and the
initial container occupancy map are exact, and the scored path starts at
`ComputePlacement`. Detection and pick are excluded so they cannot block or
contaminate placement and map-update evidence.

This supplements rather than repeats the historical place smoke: that run
passed 3/3 but still performed detection and pick, while the old two-box pack
run ended at `MAX_BOXES` and did not certify a perfect-input isolation boundary.

## Acceptance

- Three clean P0-P4 streaks satisfy every planning, physical placement,
  occupancy revision/diff/idempotency, isolation, resource and teardown gate in
  the exact plan.
- No perception node, detection call or pick motion is present in scored runs.
- Failed cases retain the first-divergence bundle before any rerun.
- Passing results are labelled place/map-only and cannot close perception,
  pick, production orchestration or full E2E gates.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| POS-1 | `claude/glm-5.3` | none; frozen geometry/place/map contracts | `88ae2db` | Eval-only perfect-input fixture, place execution and persistent occupancy validation | Exact P0-P4 matrix, 3 clean streaks, all A-E gates and complete dumps | 3x focused tests, relevant regressions, packages-up-to build, dry run, physical streaks, forbidden-input scan | Passing commit, eng note, evidence manifests, retained failures, teardown proof |

## Risks

- Directly attaching a box can accidentally become a fake production backend;
  keep fixture code confined to the eval driver/profile.
- Geometric map commit can agree with its own requested slot while physics is
  wrong; acceptance therefore compares against independently read simulator
  pose before commit.
- Only one Claude GLM-5.3 worker is currently addressed, so this item queues
  behind its earlier SIM-R1-2 item unless the user changes priority.

## Pointers

- `docs/plans/place_only_perfect_geometry_sim.md`
- `docs/plans/closed_loop_place_pack.md`
- `docs/architecture/container_geometry.md`
- `docs/architecture/production_orchestration.md`
- `.cursor/rules/debug-evidence.mdc`
