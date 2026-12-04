# 2026-10-14 -- BASELINE G3 blocked at post-release physics boundary

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_status: unknown
- status: open
- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- thread: 2026-10-14_1143_master-pack-baseline-g3-online-integration.md
- outcome: blocked
- branch: agent/eng/master-pack-baseline-g3 @ 20d548b (base 56b2a41)

## What is green

B0/B1/B3 behavioral gates, capture health (select/portal/cert typed paths all
verified on live runs), G3-0 readiness (clock=1, stamps increasing) and G3-2
regression (1212 tests, failing IDs identical to base, zero new). B1 replay
and B3 obstacle validation tooling live in `scripts/g3/` in the branch.

## Blocker (measured, not inferred)

After release the mesh-collision suitcase resting on the container trimesh
sustains ODE trimesh-trimesh contact pathology (12k rate-limited overflow
messages/run) and RTF collapses to 0.032 (2.0 s sim retreat leg in 66 s wall;
joint states starved to ~3 Hz). Post-release wall budgets then cannot hold:
6 s handoff settle expires mid-motion; the ~29.7 s-sim return leg alone
exceeds the 20-minute scored budget; two boxes cannot fit by any driver
timeout change.

## Fixes shipped on the branch (driver/instrumentation class only)

1. Copy install, not `--symlink-install` (symlink realpaths fail the
   runtime-identity overlay check).
2. Typed leg without certified admission no longer crashes
   (`DRIVER_EXC_AttributeError` on every successful route); carrying checks
   fall back to the segment contract; regression
   `test_leg_admission_none.py`.
3. Driver trial exceptions log full tracebacks.
4. `--plan-timeout 180` in the runner (driver runtime arg; frozen route
   search 60 s / certification 2 s untouched).

## Decision needed to resume

One of: (a) box collision primitive (visual mesh unchanged) or equivalent
frozen-asset collision simplification; (b) physics solver/engine contact
setting change; (c) scored budget re-scope for measured RTF. With it, B2's
live positive commit, freeze and the single scored two-box run resume from
this branch.

Evidence: `docs/status/evidence/master_pack_recovery/2026-10-14_g3/`
(verdict.md, gate_matrix.json, summary.json, b1_replay.json, b3_obstacle/,
rehearsal_01..06).

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> B0/B1/B3 behavioral gates, capture health (select/portal/cert typed paths all
> verified on live runs), G3-0 readiness (clock=1, stamps increasing) and G3-2
> regression (1212 tests, failing IDs identical to base, zero new). B1 replay
> and B3 obstacle validation tooling live in `scripts/g3/` in the branch.

## Pointers

- `scripts/g3/`
- `docs/status/evidence/master_pack_recovery/2026-10-14_g3/`

## Historical provenance

Imported from `docs/agents/eng/2026-10-14_1310_master-pack-baseline-g3-blocked.md`; original SHA-256 `7d42c87bf9bf0ae90f6c2db2bcf44031ec405bf0086bf5f02a75c4cac0f9ae56`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_status`: unknown. No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.
