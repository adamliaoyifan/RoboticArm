# 2026-10-17 -- Repaired-chain prior volume rejection audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn was progress: native physical-axis repair regression passed both placements at the original second target XY, but the second prior was not adopted. Current product remains clean15772cde; no runtime or product change this turn. Read exact second measured Prepare0236, volume0239, collision queries0241 onward and response0289 from physical_attachment_cycle01. Response is NO_VALID_GRASP with24 native collision failures:8slots x3grasps, all stage0. Regenerated box/TCP transforms match all24 submitted queries (maximum component error0); first candidate container center independently agrees within1.11e-16m. The consumer received zero choices, so this is not an adoption/transport failure.

Extracted exact map16 typed/legacy surface from bag against second Select0129 and preceding owner stats. Regenerated336 geometric placements under unchanged50mm conservative payload enclosure: zero clear envelopes. This does not prove all possible motions infeasible; these are offline enclosure counts, while the24 selected native checks are directly observed failures. Least-blocked candidate c017_012 has3unknown/0occupied cells. First8 ranked candidates overlap111–119 blocked cells. Contact run totals describe entire merged runs, not exact intersecting voxels.

Map13 volume0131 -> map16 volume0239 comparison: 10336unknown->unknown,23783free->free,64free->occupied,17occupied->occupied; no free->unknown. The best candidate's3blocking floor cells predate first placement: indices(19,15,0),(19,17,0),(19,19,0), centers(0.23,-0.21,0.555),(0.23,-0.11,0.555),(0.23,-0.01,0.555)m in container_link. This supports a fresh-observation next experiment rather than changing OCC ownership, treating unknown as free, widening collision exemptions or altering grasp transforms. The prior sidecar remains read-only. A repaired-chain dense-observation run must verify owner cells and actual prior adoption; the pre-repair dense success cannot substitute. Functional/hardware/reliability/performance gates remain incomplete. Domains7/8empty.

## Pointers

- `docs/status/evidence/placement_prior/g1/physical_prior_surface01`
- `docs/status/evidence/placement_prior/g1/physical_prior_collision_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/physical_prior_collision_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_prior_collision_audit01/console.log`
- `docs/status/evidence/placement_prior/g1/physical_attachment_cycle01/prior_boundaries`
