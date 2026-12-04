# 2026-10-04 -- ST09-I G3 box2 selection decision

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Answered `Q-20261004-3`: G3 Run01 should not be patched by increasing route
budget first. The box-2 `standard` 0.24-0.27 m IK miss needs a focused
payload/target/atlas diagnostic, then a fix generation should rerun G3 from
box 1.

## Acceptance

- Focused diagnostic identifies whether box-2 failure is payload/tool offset,
  payload atlas contract drift, collision, or true reachability.
- Any G3 rerun happens only after a committed fix generation, not on the
  unfixed Run01 candidate.

## Risks

- The `scene_tf` file-hash diagnostic is expected after the reachability
  identity split and is not by itself evidence of stale placement reachability.
- Raising route budget before checking target math may hide a standard payload
  frame/offset bug and waste scored G3 time.

## Pointers

- `docs/agents/discuss/2026-10-04_1712_st09-i-g3-box2-place-selection.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run01_20261004/`

