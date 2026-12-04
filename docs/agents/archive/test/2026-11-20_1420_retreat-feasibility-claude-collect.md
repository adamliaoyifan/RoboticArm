# 2026-11-20 -- Retreat evidence collection D1-D8 (read-only diagnosis)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: RETREAT-DATA
- revision: 7eb16ac1cd9c5629ddccecd46badb4179efa598f
- generation: 1
- plan_revision: 945ee72ad1b91051150bbfd37c70693243c56c21
- started_at: 2026-11-20T10:56:35+08:00
- completed_at: 2026-11-20T14:20:00+08:00

## Summary

Read-only D1-D8 collection pass (3/12 offline requests, 4h wall respected).
Executive finding: the g4 refusal is a container-model fidelity defect
amplified by the map-voxel representation, NOT a retreat-shape, self-
observation, transform, or physical-infeasibility problem. The real mesh has a
+Y rib (y0.93-0.97, z>=1.205) and +X end wall (surface x~0.702-0.717) that the
analytic hull omits (it admits x0.745/y0.985); the observer declares that
region initially free, then 196 columns flip to sensor-evidenced occupied
during the carry leg; the margin-0.02 voxel of the +X wall eats the camera's
real 28mm lateral clearance to a 16mm face -> 0.58mm penetration. D6 replay:
index4 refusal reproduced exactly (A); same request minus 822 voxels is
all_valid=true against the real mesh (E, counterfactual); index3 control
accepts (F). Ceiling margin 0.52-0.99m everywhere (not binding; vertical lift
cannot recover lateral clearance). Egress fallback needs orchestration only
(joint-goal backend + outside configs + release-q start all exist; missing
region/relaxation interfaces). Recommendation (not implemented): fix hull
fidelity / declared-free init first, one frozen generation before considering
fallback egress. B/C/D not_evaluated with a D7 recollection contract.

## Requirement

`Q-20261120-1` per `docs/plans/RETREAT_EVIDENCE_COLLECTION_20261120.md`
(plan `945ee72a`); no product/config/threshold edits, no live runs, g4 FAIL
preserved.

## Pointers

- `docs/status/evidence/retreat_feasibility/20261120/claude_collect/REPORT.md`
- Thread: `docs/agents/discuss/2026-11-20_1048_retreat-feasibility-claude-collect.md`
- Prior review: `docs/agents/reviews/2026-11-20_0956_packing-g4-admission-review.md`

## Pitfalls hit

- `agent_start.sh` claim refused because the OPEN row carried a short
  `plan_revision` (`945ee72a`) against the thread's full sha; normalized the
  row cell to the full sha (disclosed; no semantic change).
- Journal CDR decodes: ReadCells pages are per-request cursor pages (5 dumps
  x 9 pages); request end bounds are EXCLUSIVE (75x99x74); ReadSurface and
  ReadCells share grid indexing but surface rows must be diffed on the 3D
  dump to avoid orientation ambiguity.
- Direct native executables need the run.sh env (shared libs); isolated
  validator client must set the same ROS_LOCALHOST_ONLY as the service.
- PlanningScene wire legs carry `trajectory.trajectory.points[].positions`
  (not domain-object `knots`).
