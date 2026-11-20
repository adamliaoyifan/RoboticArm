# 2026-11-20 -- Retreat collection evidence review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed REPORT, replay adapter/cases, FK and geometry scripts, snapshot converter and container geometry architecture. Verified all36 file entries in collector manifest; no native/live rerun or product edits. Accept scoped A/E/F observations, but decision_ready=true is not justified for directly modifying hull constants. Preserve collection Result and historical product FAIL; this review narrows conclusions rather than rewriting evidence.

A reproduces the native camera/voxel refusal. E removes ALL objects whose id starts placement-prior-occ- across load-state scenes (822 removals, not demonstrated822 unique physical voxels), then validates against the remaining scene. This proves the retained scene accepts this sampled route without those objects; it does not isolate voxel2, certify real physical safety or justify removing observed obstacles. F is a positive adapter control. B/C/D remain not_evaluated; no measured global-egress benefit.

## Acceptance

Before choosing a product geometry repair, resolve these evidence gaps:

1. d2_fk_sweep.py uses link origins only, sampled from issued rather than feedback trajectories; it discards robot collision extent, held-box extent and raw sensor timing. Zero origin-cell intersections cannot refute all self-observation. Raw depth/TF attribution remains unavailable.
2. d3_d5_extract.py computes END_X-camera_origin_x with END_X=0.717 chosen from a vertex distribution, not robot surface-to-triangle distance. Its28mm is an origin offset, not body clearance. Three sampled configurations and link origins do not establish swept full-arm ceiling clearance of0.52m. Need collision shape transforms, padding and full trajectory surface distances; distinguish finite samples from continuous certificate.
3. d2_scene_mesh.py computes mesh pose Rc/tc but applies neither to its point tests; comments explicitly leave frame unknown. Bind object pose, mesh pose and container transform, even if their composition later proves identity. Vertex histograms/nearest vertex are not a local triangle surface or solid containment proof. Bind simulator visual/collision mesh to planning mesh before calling it physical ground truth.
4. Separate geometry discrepancy from the cause of observation and conservative voxel growth. Reproduce the converter's exact implicated columns, quantify quantization, column extrusion and margins independently; same origin/voxel lineage across maps. Removing all columns does not localize an individual object's contribution.
5. Hull reduction alone does not prove the actual consumer will avoid this camera path: hull constrains payload, whereas refusal concerns the camera. Show preparation and execution collision-model consistency and model hashes. Unknown initialization can refuse earlier without creating feasibility; it is not automatically a repair that passes the product gate.

No new live run, hull constants, margin change or obstacle deletion is approved by this review. Static geometry must use authoritative deployment configuration/measurement and shared descriptor identity; Gazebo mesh can be offline reference, not a second online geometry oracle (docs/architecture/container_geometry.md). Inner ribs may require an explicit structural-obstacle model rather than forcing a nonconvex structure into the existing convex hull contract.

## Pointers

- docs/plans/RETREAT_EVIDENCE_COLLECTION_20261120.md
- docs/agents/discuss/2026-11-20_1048_retreat-feasibility-claude-collect.md
- docs/status/evidence/retreat_feasibility/20261120/claude_collect/REPORT.md
- docs/status/evidence/retreat_feasibility/20261120/claude_collect/d2_fk_sweep.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect/d2_scene_mesh.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect/d3_d5_extract.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect/d6_replay.py
- docs/architecture/container_geometry.md
