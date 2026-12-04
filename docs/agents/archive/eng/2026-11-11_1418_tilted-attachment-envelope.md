# 2026-11-11 -- Measured tilted attachment enclosure

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: 9784cb50
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Preserve measured box/contact poses and conservatively enclose nonparallel axes.
The full operation provider and production adoption remain unfinished.

## Requirement

User explicitly approved retaining measured contact attitude and expanding the
existing conservative envelope. Keep existing support, quality and collision
gates. Do not invent a physical tilt limit or unavailable geometric prior.

## Changed

Nonparallel axes use existing height-growth allowance on both box-Z sides and
existing away-position allowance on both tool-Z sides, followed by continuous
corner yaw extrema. No face-direction guess is needed. Parallel construction
and identities remain unchanged. Full transformed envelope orientation remains
mandatory for scenes, endpoints, hull and occupancy consumers. A larger envelope
can reject additional routes; construction alone grants no contact permission.

## Verification

125 focused tests passed, zero skipped. Independent Rodrigues-matrix evaluation
of 24 deterministic tilt/yaw cases checks 554496 expanded corner/error samples.
All 12 saved parallel baseline digests match. Frozen geometry retains nominal
input; full-pose conversions round-trip. Real generated-message CDR, private
phase-scene geometry and endpoint requests retain the full orientation. Flattened
released-world geometry is refused. Pre-change unsupported-tilt reproduction and
input are preserved; this is a source-established fixture, not a real sensor run.

## Result

Enclosure prerequisite committed at `33a4e4fb`; existing ST-3 claim remains open. Continue
measured directed-quality consumer and candidate/root-service adoption. No new
atlas, physical tilt acceptance, native tilted collision or deployment throughput
claim. Shared deployment cleanup remains dirty and is not frozen for sampling.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/tilted_envelope_01/`
- `st09_contracts/payload_envelope.py`
- `docs/architecture/placement_prior.md`
