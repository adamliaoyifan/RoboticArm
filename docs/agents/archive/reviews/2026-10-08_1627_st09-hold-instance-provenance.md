# 2026-10-08 -- Hold instance provenance boundary

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of user report only, no source audit or simulation. Five geometric temporal-hold instance tests establish the described ROI isolation, not end-to-end pick admission or real-frame replay. Startup SIGKILL before observation provides no perception result; script SIGTERM is separate from Gazebo termination. Cause of SIGKILL is unestablished.

Critical remaining contract: synthesizing an instance ID from a historical temporal_hold must not silently promote it to a fresh measured target. Carry provenance, source timestamp/track identity and current observation support through the instance and DetectionFrame pipeline. Test a hold-only mask with fresh depth and valid support: under the existing hold-refusal policy it must not authorize merely because positive IDs now exist. If another documented observation method can establish a new measure, that must be explicit, not inferred from allocation of an ID.

Also test current-box plus its hold continuation without accidental target splitting or preference for the hold; two current detections remain separate; newly allocated IDs do not collide; boundary/background pixels inside a rectangular hold ROI do not become trusted single-object geometry solely due to the rectangle. Clarify whether assignment is limited to valid cargo pixels and preserves current instances. Keep the association gate unchanged.

Arm self-filter gap is source-established as reported: strip and tool meshes omit articulated arm geometry. This is independent of the immediate temporal association repair. Plan a separate articulated self-filter using acquisition-time camera/link transforms and depth-aware visibility/occlusion handling so robot projections cannot erase nearer real cargo. Do not make full self-filter implementation an automatic prerequisite to the narrow observation test when invalid association remains fail-closed.

Before another startup inspect bounded launch/system evidence for SIGKILL (OOM/cgroup or external stop are hypotheses). Ensure capture and preflight are ready, then one pickup-only observation after provenance tests; no full n=3 yet. Successful startup is not assumed after repeated unexplained termination. No new runnable task dispatched by this note.

## Pointers

- `docs/agents/reviews/2026-10-08_1607_st09-robot-points-instance-loss.md`
- `docs/agents/reviews/2026-10-08_1221_st09-pick-instance-ambiguity.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- Reported test class: `TestTemporalHoldInstance`.
