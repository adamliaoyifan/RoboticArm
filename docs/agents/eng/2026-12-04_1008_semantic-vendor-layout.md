# 2026-12-04 -- Canonical YOLO and CLIP asset directory

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Moved local YOLO and CLIP assets into third_party/perception/vendor. Updated CMake source asset installation, provisioning scripts, CLIP source discovery, real-cell launcher exports, asset checks and regression fixture lookup. Existing formal closed-loop installed-share resolution remains unchanged. Old source directories and root YOLO retain local compatibility symlinks for 362 existing installed links; only one physical YOLO checkpoint remains in the source tree. Large assets remain ignored. Explicit overrides remain supported. No robot or simulation launched and no full colcon rebuild performed.

## Verification

Semantic segmenter suite: 60 passed, 1 failed. The failing TestUpdateCopyOutput.test_update_copies_stamp_and_frame expects instance_map=None; HEAD module independently reproduces the same failure. Actual CLIP CPU loading and YOLOWorld set_classes succeeded from canonical resources. Real CMake asset install block configured and installed into a temporary prefix; installed YOLO and CLIP SHA256 match original weights. Changed Python and shell syntax passed. No model-content changes.

## Pointers

- `third_party/perception/vendor/README.md`
- `src/luggage_perception/CMakeLists.txt`
- `docs/status/evidence/2026-12-04-semantic-vendor/summary.json`
