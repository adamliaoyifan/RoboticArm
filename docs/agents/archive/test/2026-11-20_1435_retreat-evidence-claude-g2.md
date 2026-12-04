# 2026-11-20 -- Retreat evidence correction g2 (G1-G6 isolated controls)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: RETREAT-DATA
- revision: 85c4b9bcff7bdfb24dc4a51f35127de891aa7812
- generation: 2
- plan_revision: eb24cef990555f11b193c5f58312bd6aaf24ef8f
- started_at: 2026-11-20T12:25:55+08:00
- completed_at: 2026-11-20T14:35:00+08:00

## Summary

Read-only G1-G6 correction pass (5/6 native calls, 4h wall respected).
Transforms bound: CollisionObject.pose carries the container placement;
composition matches scene config to 8.9e-16m; archived mesh == 8k planning
STL; sim physics is a 2k decimation. FK validated (9.9um / 2.5e-11rad); with
real collision bodies at the archived validator policy the camera stays
>=18.7cm from the planning mesh, penetrates ONLY the voxel (sample181,
retreat end), no body touches the mesh on any leg (min 0.19m), and
full-body overlap with the 196 flipped columns is zero incl. payload.
Lineage: culprit = column (73,46) run z38-73 -> 0.72m column, margins h=0.02
v=0.00, converter parity field-exact (4.4e-16m); 274 unique ids x3 scenes.
Replay: R0 bit-identical refusal; R1 culprit-only removal -> accepted
(single-object attribution, no second collision); R2 all-OCC accepted; R4
probe rejected at sample0; R5 positive accepted. Repair: initialization
option decision_ready=true (same conservative columns at prepare and
execute; local check already full-arm); structural-obstacle option blocked
on deployment geometry; gen1 hull recommendation withdrawn. Claim ledger
(7 entries) supersedes gen1 wording. g4 FAIL preserved.

## Requirement

`Q-20261120-1` generation2 per
`docs/plans/RETREAT_EVIDENCE_CORRECTION_G2_20261120.md` (plan `eb24cef9`).

## Pointers

- `docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/REPORT.md`
- Thread: `docs/agents/discuss/2026-11-20_1223_retreat-evidence-claude-g2.md`
- Gen1: `docs/status/evidence/retreat_feasibility/20261120/claude_collect/`
- Review: `docs/agents/reviews/2026-11-20_1143_retreat-collection-review.md`

## Pitfalls hit

- CollisionObject has BOTH an object-level `pose` and per-primitive/mesh
  poses; gen1 checked only mesh_poses and wrongly printed identity. Bind
  the full composition and verify against an independent placement source.
- Python geometry adapter: two silent bugs (dropped collision-origin
  translation; dropped chain translation) both produced plausible-looking
  numbers — validate FK against an archived native transform (position AND
  orientation) before trusting any derived distance, and reconcile adapter
  output against the native verdict (0.58mm penetration) as a fixed point.
- ReadCells evidence_sources encodes active (0=inactive); the converter's
  blocked criterion is active AND state!=free, not sensor-only — sensor-only
  re-derivation gave a wrong run and a phantom margin discrepancy.
- Vertical vs horizontal snapshot margins are configured independently
  (here 0.00/0.02); solve both from serialized dims + run bounds.
