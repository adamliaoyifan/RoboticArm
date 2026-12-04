# 2026-10-16 -- Occupancy commit source review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed dd437fda and 5216f056 in /tmp/elfin-master-pack-baseline-g3.
The Select-to-pending refresh fixes the identified stale preview write, but
the claimed verified-commit contract is not closed. Plan B remains a design
memo, not a dispatch-ready execution plan. No product code was changed and
no simulation was started. An unrelated dirty motion_planner_node.py was
left untouched.

## Findings

1. P1: pack_eval_driver.py:347-371 returns no anchor for missing/nonfinite
   verify or transform errors. The production call still declares
   measured_source=verify_placed_box. Mapper tolerance <= 0 bypasses the
   anchor check. The new tests explicitly preserve this fallback. Require
   verified provenance in the production profile; isolate legacy permission.
2. P1: cargo_volume_mapper_node.py:726 accepts caller-controlled tolerance
   without finite/range validation. NaN skips the check and infinity permits
   any finite discrepancy. The anchor is still caller-supplied, with no
   verified record identity binding. A callback probe using the actual AST
   of _on_add_v2 and stubbed unrelated dependencies accepted a 0.65 m
   discrepancy for both tolerance=0 and tolerance=NaN, one mark each.
3. P2: pack_eval_driver.py:306 refreshes slot/meta/pending but leaves
   _pending_center_local and _pending_audit at the compute preview.
   Lines 584/670 append that stale center to _committed_ledger_boxes;
   _corridor_audit consumes this ledger. Diagnostic occupancy and actual
   committed selection can therefore still disagree after a slot change.
4. P2: pack_eval_driver.py:660 appends _frame_placed_records on any non-None
   response, before checking add.success. TypedDriverAdapter._call returns
   unsuccessful responses unchanged. A rejected map commit can therefore
   still enter the local placed list. This predates this patch but remains
   inside the claimed commit-source closure scope.

## Verification

- Source-focused tests: test_pack_commit_source.py and
  test_add_placed_verify_anchor.py: 11 passed, no skips.
- Environment: /opt/ros/humble plus the G3 worktree install; source packages
  prepended for perception, planning and description.
- Additional isolated callback probe: tolerance 0 and NaN both accepted the
  0.65 m disagreement. No live ROS service or whole-chain assertion.
- The claimed broad regression counts were not rerun in this review.

## Plan B Requirements

- Replace the claim that A is fully complete with its actual implemented
  subset; remaining verified provenance and local ledger closure are explicit.
- Define immutable snapshot identity including mapper epoch, revision,
  occupancy content digest, geometry/frame identity and confirmation state.
  Bind selection and commit provenance to their original identities rather
  than stamping them with the newest cached revision.
- Define per-phase revalidation for own release/commit events versus external
  changes. Blanket revision equality may block the necessary unloaded exit.
- Specify update idempotency, replay/restart semantics, expected-revision
  atomicity, and rejection leaving both map and all consumer ledgers unchanged.
- Define verified evidence ownership/ID, freshness, box identity, dimensions,
  orientation, server-owned tolerances and retained provenance. Simulation GT
  anchors are an explicit evaluation profile, not deployment sensing.
- Add exact workload, commands, frozen revision/install requirements,
  minimum samples, thresholds and pass/not_evaluated rules before dispatch.
- Preserve immutable planning snapshots. Copies are useful; unbound or
  inconsistent versions are the defect, not copying itself.

## Pointers

- `dd437fdadcbb01d9c8d767a4d30c7e56063857dc`
- `5216f056`
- `/tmp/elfin-master-pack-baseline-g3/docs/plans/occ_owner_refactor_plan_b.md`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/pack_eval_driver.py`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/cargo_volume_mapper_node.py`
