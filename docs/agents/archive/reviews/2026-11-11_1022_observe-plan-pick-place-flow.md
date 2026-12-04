# 2026-11-11 -- Observe then jointly plan pick and place

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User accepts endpoint proposals joined by carrying-path validation and selects observation-before-action as the intended product flow. Added design section 12: distinguish pick observation pose from final contact pose, bind measured box plus ULD OCC and actual joints, return a complete staged plan before executing alignment/pick, and include J6 adjustment in the checked full-joint pregrasp trajectory. No post-planning standalone J6 rewrite.

The carrying plan before physical attachment remains conditional on the predicted grasp. After attachment confirmation, validate actual binding and reuse the planned trajectory where valid, with bounded repair only if needed. Attach/release are explicit stage barriers with correct scene transitions. This turn edits discussion documents only; no code changes, dispatch, simulation or execution.

## Pointers

- `docs/plans/MOVEIT_ATLAS_GRASP_CLOSED_LOOP_20261111.md`
- `docs/architecture/placement_prior.md`
