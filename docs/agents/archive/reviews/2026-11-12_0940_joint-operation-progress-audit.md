# 2026-11-12 -- User-requested 12-hour implementation and hardcoding audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Audit window is 2026-11-11 21:40 through 2026-11-12 09:40 +08:00. Git records only documentation commit 52d26d7a within that window; runtime/action/native-fixture changes remain uncommitted. Existing 21:52 progress and preserved case manifests establish the integration work, but Git cannot assign each uncommitted line to an exact hour. Atlas resampling and earlier candidate/atlas/planner implementations predate the window. No code behavior changed or tests rerun for this audit.

## Findings

- Last-window work primarily connects actual MotionPlannerNode ownership, typed ExecuteJointOperationV2, original timed legs, O refresh, attachment/release and observed adoption; it is not a demonstrated ComputePlacement or graph-search speedup. Offline_02 has 115 passes. Native_cycle_02 fails after five legs and confirmed release; empty retreat remains unsubmitted.
- The reproduced seal defect samples TCP before a synthetic 6.3-second blocking seal. Pending adapter fix rereads TCP after confirmation and separates physical seal success from unqualified measurement. Latest TF reread plus nonregression does not establish acquisition after the seal barrier.
- Ordinary O revision changes now use separately bound current-source evidence. Collision-equivalent maps compare full classified volume/surface plus world identity. Changed geometry gets bounded revalidation of original knots, not automatic acceptance or replanning. The preserved retry actually refused sample0 voxel/cup contacts. Physical clearance/duplicate representation remains unproved.
- Finalization/storage/terminal callback regressions address retained ownership and mutex release. These are execution correctness, not route-search optimization.
- Existing ComputePlacement V2 still calls ordinary solve_placement. Structural search remains default false; this task has not integrated production next_batch continuation or the separate region lineage.
- New preparation adapter reuses generate_candidates and rank_payload_clearance. The latter uses a 3D prefix sum for eight-corner AABB blocked-count queries and stable clear-first ordering; blocked AABBs remain fallback. This predates the audit window and does not remove initial candidate enumeration.
- Hardcoded coverage restrictions exist: volume-backed candidate top_n=2048; default placements select pool[0] plus shallowest pool member only, each with a half turn; preparation node passes max_candidates=8, global branch attempts=3, per-candidate attempts=2 as literals. Library arguments are configurable but node bindings are not ROS parameters. Arbitrary selected centres do not each receive exhaustive four-yaw enumeration. Tool proposals use two half-turn-related hints and return first fully contained geometric centre per hint; quality rejection does not resume that centre search.
- Other configurable defaults are not measured optimums: slot limit256, geometric centre checks256, certification reserve5s, atlas refinement1s with >=half remaining time reserved for fallback, current-source attempts2. The prepare request cap10s is an additional literal bound in both node and preparation admission. Resource/tolerance values must not be presented as hardware calibration or proven latency improvements.
- Atlas consumer genuinely refines contact/transit pairs and their recorded targets in the current carrying scene; exact contact/release queries are separate. Manipulability/neighbor confidence/lift clearance are currently transported/logged, not used to rank the new joint-operation candidates. Refined pair paths are checked, but the adapter passes resulting seed hints to endpoint solving rather than directly reusing those paths in final trajectories. Earlier status wording must not imply complete quality-metric consumption or trajectory reuse.
- Within-request pick alignment reuse and skipping alternative place branches after a pick alignment miss are existing local savings; no persistent successful-trajectory cache, new graph-search algorithm, full conditional depth domain, capacity optimization or measured cold/warm speedup was completed in this window.
- Current execution still checks live O. No frozen-map execution, own-box voxel erasure, relaxed cup containment, guessed force/current detector or post-seal grasp rewrite was added. Post-release observed-top check currently requires all raster centres inside the physical top to be occupied within one map voxel in height; this is a conservative, unqualified wrist-visibility policy, not proof of exact physical placement or box identity.

## Pointers

- docs/agents/discuss/2026-11-11_2057_joint-operation-full-integration-g2.md
- docs/agents/eng/2026-11-11_2152_joint-operation-release-map-review.md
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-INTEGRATION/g2/offline_02/manifest.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-INTEGRATION/g2/seal_sample_audit_01/finding.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-INTEGRATION/g2/native_cycle_02/native_contact_summary.json
- src/luggage_planning/luggage_planning/joint_operation_prepare_node.py
- src/luggage_planning/luggage_planning/joint_operation_preparation.py
- src/luggage_planning/luggage_planning/joint_operation_candidates.py
- src/luggage_planning/luggage_planning/joint_operation_planner.py
- src/luggage_planning/luggage_planning/joint_operation_atlas.py
- src/luggage_planning/luggage_planning/placement_prior_requests.py
- src/luggage_planning/luggage_planning/placement_prior_ranking.py
