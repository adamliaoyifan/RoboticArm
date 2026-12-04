# 2026-10-15 -- Master merge coverage review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed master HEAD a920f4bd0a1549447da059c5a62461d05095b35c and current dirty
workspace against archived ST09-I and subsequent BASELINE G2/G3 branches. Historical
ST09-I product code is present. Later BASELINE fixes are not merged; local staged
assets and modified files must not be confused with committed master content.
No merge or product edit was performed, and no simulator/service was started.

## Findings

1. P1: The zero-voxel commit fix from G1/G2 is absent. At
   src/luggage_perception/luggage_perception/cargo_volume_mapper.py:582, a finite
   out-of-grid box is appended before rasterization and advances revision. A direct
   current-source probe returned true for center [50,50,0.15], size [0.2,0.2,0.2]
   in a 1 m grid: revision 1 -> 2, occupied_count=0, committed_box_count=1.
   G2 contains the explicit zero-voxel rejection and behavioral regression.
2. P1: Accepted G2 planning repairs are absent. route_producer.py:1279 still counts
   all staging nodes; there is no _screen_carrying_anchors production gate.
   Payload-aware registration, exact scene/checker identity, current-entry retreat
   twins, and joint-edge interpolation screening/densification remain in G2.
   moveit_edge_adapter.py:1039 still has the old _retime signature. Consequently
   G2's two successful frozen-request results cannot be attributed to master.
   This finding is source comparison, not a new live reproduction.
3. P2: The later G3 no-admission execution repair is absent from the working driver.
   place_smoke_driver.py:1845 and :1874 still call leg_admission.get unconditionally,
   unlike the None-aware change at 20d548b2. This can fail when the typed response
   has no admission record. G3 remains blocked for a separate reported physics issue;
   its other changes are not automatically approved for wholesale merge here.
4. P2: deploy_update/inch20 reproducibility is incomplete on committed master.
   Several scene/model/Atlas files are only staged, Atlas YAML/NPZ also modified,
   robot_description.xml and seed_chain files untracked. The G1 launch prompt repair,
   baseline_update poses, typed driver fixes and associated tests/assets remain in
   the BASELINE branches. Do not merge this dirty tree wholesale: unreviewed scoring
   and seed-chain changes coexist with asset work.

## Historical ST09 Coverage

git merge-base --is-ancestor a9f3d4c3 master succeeds. Comparing master with
archive/rescue-st09-i-tools-20261013 over src and st09_contracts yields no differences.
The ST09-I test directory is also identical. Under scripts/st09_i, only these two
archive-only visualization tools are missing:

- render_pick_size_ambiguity.py
- render_placed_occ_attempts.py

They are not runtime dependencies. Therefore, if "necessary code" means the older
ST09-I lattice fixes only, no core runtime omission was found in that comparison.
This corrects any implication that restoring the old worktree was needed because
its runtime changes had never reached master. Historical evidence recovery is a
separate missing-artifact issue and is not repaired by source merges.

## Verification

Follow-up at the user's request read committed blobs with `git show master:<path>`,
not working files. Master still resolves to a920f4bd. anchor_payload_gate.py,
boundary_capture.py, scene_tf_deploy_update.yaml and robot_poses.baseline_update.yaml
are absent from that tree. The committed driver still dereferences leg_admission
unconditionally at lines 1692 and 1721 (working-tree line numbers differ). The
committed producer retains has_staging=bool(nodes_by_region(...)) at line 1279.
The previously identified G2 functions and zero-voxel guard are absent from the
committed versions as well. The producer, edge adapter and mapper working files
have no diff against master, so their earlier observations also apply to master.

Against current master sources, with explicit source PYTHONPATH:
test_corridor_lattice.py and test_lattice_route.py: 23 passed in 0.29 s.
The zero-voxel counterexample above imports the primary workspace mapper directly.
No full regression, source/install identity audit, G2 replay or online execution
was performed. 56b2a41 is not an ancestor of master. G3 branch tip is 20d548b2.

## Next Boundary

Preserve the distinction between historical ST09 completeness and later BASELINE
integration. Scope any next merge to the reviewed G1/G2 dependency chain, with
per-file conflict review and its focused/regression evidence; separately review G3
driver changes. Do not automatically include uncommitted seed-chain or alter physics.
No goal status changed in this review.

## Pointers

- `docs/agents/reviews/2026-10-14_1124_baseline-g2-review-closure.md`
- `docs/agents/discuss/2026-10-14_1143_master-pack-baseline-g3-online-integration.md`
- `src/luggage_perception/luggage_perception/cargo_volume_mapper.py`
- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `agent/eng/master-pack-baseline-g2`
- `agent/eng/master-pack-baseline-g3`
