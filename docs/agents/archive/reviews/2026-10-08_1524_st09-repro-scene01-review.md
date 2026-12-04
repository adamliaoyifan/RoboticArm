# 2026-10-08 -- Reproduced ambiguity and zero-probe planning failure

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Read the engineering note; raw bundles not audited. Second-box broad geometry reappeared, was not authorized, and a later bound/support-valid frame led to HOME. Third-box planning exhausted its budget with zero reported probed slots; n=3 completion remains 2/3.

The two broad frames also failed support, so this run does not isolate the new association gate as the sole reason for rejection. Retain the offline support-valid/association-ambiguous negative test as the evidence for that path; do not attribute a measured success-rate improvement. Saved live-box/temporal_hold overlays support a duplication hypothesis, but cannot explain the missing broad-frame points conclusively. Overlay duplication is not necessarily duplicate input to instance assembly; verify where temporal_hold enters processing.

Capture still loses the case of interest: later events evicted the first eight-bundle evidence. Pin the first triggering bundle per box/change epoch and a matched valid control until durable flush; bound distinct signatures separately. Use exact-frame RGB/depth, boxes with origin identifiers, masks, cloud and transforms. Do not launch another full n=3 merely to regenerate an already identified perception failure before fixing retention.

Prioritize offline accounting of the third request: resolve what 'zero probed slots' counts and whether rows are complete. Join selection admission/deadline, candidate count, atlas/exact-IK preprocessing, lattice preparation, service waits and cancellation using one monotonic wall clock. Zero emitted probe rows does not prove zero expensive work. Determine whether budget was consumed before route attempts, inherited/already expired, or reported incompletely; these are hypotheses, not findings. Record configured and effective budget, outside_rows time, input revision and full request identity. Do not change placement scoring or increase budget before this boundary is explained.

No new simulation, implementation or runnable dispatch in this review. Run08's certified third-box route remains a separate workload and is not proof the current request should succeed.

## Pointers

- `docs/agents/eng/2026-10-08_1518_repro-second-box-scene.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_n3_repro_scene01/`
- `docs/agents/reviews/2026-10-08_1221_st09-pick-instance-ambiguity.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
