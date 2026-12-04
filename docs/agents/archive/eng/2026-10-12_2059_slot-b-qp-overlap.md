# 2026-10-12 -- Slot B versus the carry QP

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Slot B's target has two exact IK branches, and the offline joint-space
path meets the hull, box-A, rate, and endpoint checks. That problem is
the same one the preserved carry QP states: a polyline is only a
reference. Do not revive the stripped OSQP chain for this slot. The
seed-fix and container-body recommendations are superseded by
`docs/agents/reviews/2026-10-13_1135_slot-b-plan-review.md`.

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/failure_replay.md`
- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/slot_b_ik_probe.json`
- `docs/plans/qp_carry_trajectory.md`
