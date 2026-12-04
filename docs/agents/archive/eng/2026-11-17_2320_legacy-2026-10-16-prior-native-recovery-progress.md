# 2026-10-16 -- Native Cartesian recovery and timing finding

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress checkpoint `81ecda55` in isolated placement-prior worktree. Goal and
CORE remain incomplete. Added an offline native replay of saved req-1a edge-0000
with changed attachment transforms preserving all requested box waypoints.
New TCP start is solved by IK; original collision policy and step/jump settings
are retained. Saves modified request, scene, geometric and timed trajectory CDR.

Initial run lacked package mesh resources, so its results are excluded. Preserved
that run and added a fail-closed model geometry guard before rerunning with the
isolated workspace setup. Valid resource run reproduces baseline fraction
0.9833333333333333 and 18.74924mm box endpoint gap. 20/40/80mm world-X TCP shifts
each yield fraction 1 and 121 geometric states; 20mm endpoint position error is
8.94e-9m. This is one Cartesian edge, not a complete production route or measured
sealable grasp. Current resolved model resource hashes are recorded.

Native default TOTG is explicitly not production timing acceptance. Applying
the existing project rest-to-rest retimer (0.3/0.3 scales) to the recovered
geometric knots and evaluating analytic quintic extrema gives peak acceleration
0.403526 rad/s^2 for 20mm versus unchanged 0.349066 cap. Baseline, 40mm and 80mm
also exceed the cap. Therefore geometric recovery is demonstrated, executable
trajectory acceptance is not. No hardware motion, simulation or live scene
mutation occurred. Next work must address timing without relaxing limits and
then verify full service-chain/route, measured cycles and paired performance.

## Pointers

- `docs/plans/placement_prior_g1.md`
- `docs/status/evidence/placement_prior/g1/cartesian_recovery01/manifest.json`
- `docs/status/evidence/placement_prior/g1/cartesian_recovery02/manifest.json`
- `docs/status/evidence/placement_prior/g1/cartesian_recovery02/site_retiming.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`

## Historical provenance

Imported from `docs/agents/eng/2026-10-16_prior-native-recovery-progress.md`; original SHA-256 `78275d88827d6d4d428a045ae8efc1e30a00d38dc57d679acaa14ba156063aee`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
