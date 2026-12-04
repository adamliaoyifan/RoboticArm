# 2026-10-15 -- BASELINE G3 wave 2: route executes end to end; blocked on box geometry reference chain

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_status: unknown
- status: open
- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- thread: 2026-10-14_1143_master-pack-baseline-g3-online-integration.md
- outcome: blocked (wave 2)
- branch: agent/eng/master-pack-baseline-g3 @ e7fe0ed6 (base 56b2a41)

## Applied in this wave

1. User decision 2026-10-15: placed-box primitive collision
   (`collision_kind="box"` on the release body only; carry/pick keep mesh;
   visual mesh unchanged). The ODE trimesh pathology and RTF collapse are
   GONE — rehearsal_09 ran the full certified route at healthy RTF.
2. `execute_wait_timeout_sec`: the ExecuteTrajectory wall wait is floored
   at the leg's own trajectory duration x2+10 s (rehearsal_07 died at
   RTF 0.98 with a 45 s deadline against a ~45 s transit leg).

## Current first unmet gate (G3-3 place verify)

Perception-measured box height 0.4174 is ~2x the physical resting
thickness ~0.209 (XY measured correctly; G1-identical => systematic).
Placement consumes the measured height -> all 828 slot z one half-height
(0.104 m) high -> 15.5 cm release drop -> landing 5.7 cm off in XY ->
PLACE_VERIFY_XY fails closed (correctly). Same inconsistency family as
the GT record, tier STLs (2-unit AABB at SDF scale 1.0) and G1's
GT-vs-detection z offset — the known "GT reference mismatch" backlog
item, now with an operational consequence.

## Decision requested

Reconcile the box geometry reference chain (truth source: mesh extents /
catalog / measurement; fix the height reference on the frozen
perception/asset surface). Placed-body primitive extents then set from
the same source; rehearsal resumes from this branch. Keep-alive of the
swapped placed body's Gazebo GT record is a small follow-up if eval
needs placed-box truth.

Evidence: docs/status/evidence/master_pack_recovery/2026-10-14_g3/
(verdict.md updated, gate_matrix.json, summary.json wave2, rehearsal_07-09).

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> 1. User decision 2026-10-15: placed-box primitive collision
>    (`collision_kind="box"` on the release body only; carry/pick keep mesh;
>    visual mesh unchanged). The ODE trimesh pathology and RTF collapse are
>    GONE — rehearsal_09 ran the full certified route at healthy RTF.
> 2. `execute_wait_timeout_sec`: the ExecuteTrajectory wall wait is floored
>    at the leg's own trajectory duration x2+10 s (rehearsal_07 died at
>    RTF 0.98 with a 45 s deadline against a ~45 s transit leg).

## Pointers

- `docs/status/evidence/master_pack_recovery/2026-10-14_g3/`

## Historical provenance

Imported from `docs/agents/eng/2026-10-15_1115_master-pack-baseline-g3-wave2-blocked.md`; original SHA-256 `fb2e731a4900cc8a81d7e2d83bdff132edc59dc77e182ecb1233be2a3c9ce6f2`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_status`: unknown. No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.
