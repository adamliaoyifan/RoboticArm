# 2026-11-12 -- Full operation baseline status review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only evidence review requested by the user; no new simulation or product
change. Full observed S20 Gazebo baseline remains open. The most recent live
attempt (cycle04) refused the first observation goal, before placement planning,
for elfin_link6 versus airport_container_real. Exact-q static replay localizes
that model collision at the upper front rim; it contains no O obstacles and
link6 padding is zero. This is not evidence of physical impact or box-box
inflation. Earlier observed O replay has only0.919% known active volume and zero
common-placement candidates. A complete-world replay finds two valid IK branches
for one diagnostic camera view, but live visibility and sufficient coverage remain
unverified. Neither result establishes physical placement impossibility.

Static scene admission and ordered aperture routing were subsequently implemented
and tested in isolated native fixtures. No full S20 carried-box/controller cycle
has rerun to demonstrate them. Full-model atlas states were requalified (12,098),
but actual use in a successful operation remains unwitnessed. Complete unloaded
exit, observed post-release adoption, and the pending5cm margin/release and local
vertical-motion review must remain explicit integration obligations, not newly
observed failures. Bare sim launch still defaults to legacy_segments; the checked
joint_operation profile selects the intended chain. Source/install migration
passed checks but does not change that default. Previously queued foreign-sim
ownership was not rechecked and is not asserted as a current blocker.

Recommended order: validate the full-scene observation view and actual O coverage;
obtain admitted placements; run the latest full-model grasp-bound aperture plan
with qualified atlas consumption recorded; execute attachment/release/retreat and
observed adoption with phase-specific failure artifacts. Review release/clearance
and complete exit before claiming the user's full entry/exit baseline. No new
collision margin, target constant, success rate or latency claim is introduced.

## Pointers

- docs/agents/discuss/2026-11-12_1735_gazebo-operation-integration.md
- docs/agents/eng/2026-11-12_1735_gazebo-operation-integration.md
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-GAZEBO-OPERATION/collision_review_01/summary.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-APERTURE-ROUTING/summary.json
- docs/status/evidence/planning_route_layout/20261112/summary.json
- src/luggage_gazebo/config/joint_operation.profile.yaml
- src/luggage_gazebo/launch/sim_world.launch.py
