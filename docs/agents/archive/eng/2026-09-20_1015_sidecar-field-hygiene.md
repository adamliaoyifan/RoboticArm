# 2026-09-20 -- Sidecar/eval field hygiene (four review nits)

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done

## Summary

User-directed fix of the four field nits recorded at 71e2f19, so eval
on-disk artifacts stay consistent, readable, and accurate. Committed at
4219010 with one test per fix. eng/cursor is concurrently running an
in-flight catalog-remediation wave that also edits
site_pick_replay.py; only my hunk was staged (patch-filtered), their
working-tree changes are untouched, and a coordination reply was left in
their thread.

## Changed

- 4219010 eval: make recorded sidecar fields match reality
  - site_pick_replay.py: re-arm path rewrites index.json tf_edges_file
  - replay_evaluate.py: minimal-mode ply_vertices is null, not 0
  - bag_tf.py: injective v2 npz escaping + escape_version marker
  - backfill_pickup_labels.py: reset_stats per label (tf_mode accuracy)
  - make_tiny_replay_bag.py: opt-in camera_tf_stamps dynamic edges
  - +4 tests (upgrade pointer, minimal null, escape round-trip incl.
    v1 compat, per-label tf_mode)

## Verification

ROS humble, source tree first on PYTHONPATH: perception 969 passed +
2 skipped (was 967 + 4 new; -2 from eng/cursor's in-flight test
adjustments outside these files), planning 391 passed (their +3 new
in-flight tests included).

## Pointers

- docs/agents/discuss/2026-09-16_1228_dirty-tree-defect-audit.md
- docs/agents/discuss/2026-09-18_1140_real-scenario-packing-defects.md
