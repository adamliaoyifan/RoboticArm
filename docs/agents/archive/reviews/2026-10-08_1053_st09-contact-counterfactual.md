# 2026-10-08 -- Suction contact counterfactual review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of reported contact_capture03 results; raw contacts and implementation not independently audited. Approve in principle one bounded non-scored single-factor diagnostic, not a production collision change or runnable dispatch. Observed coincidence supports testing suction_panel_collision_4 as a contributor; insert/descend contacts without large error show contact occurrence alone is not sufficient.

Prefer a narrowly scoped box-to-collision_4 physics filter if supported and verified. Otherwise temporarily omitting that one Gazebo collision geometry is an acceptable diagnostic with a broader-intervention caveat: it changes all interactions involving that shape, not only the box pair. Keep box collision, remaining suction shapes, arm/environment collision, MoveIt geometry/ACM, mass/inertia, attachment, servo parameters and trajectory timing unchanged. Record exact generated model diffs and hashes and isolate the diagnostic profile from normal launches.

Use the exact submitted short transit from contact_capture03, matching initial joints, box-to-tool transform, static follow behavior and scene. Replanning would confound the comparison. Setup/reset motions must themselves be valid; the modified shape cannot justify new paths. Content preflight must establish contact, pose and controller capture before motion.

Report matched reference trajectory, joint2 error RMS/max, count/time above 0.03 rad, error at action result, convergence time, follow error and contacts on all remaining shapes. If the reference/start conditions differ, declare comparison inconclusive. Contact disappearance plus a marked tracking change supports contribution in this fixture, not universal necessity or sufficiency. If error persists with no replacement contact, that pair is not necessary for this fixture's lag. New contacts, mismatched states or missing telemetry leave the result inconclusive. Do not adjust more variables during the run.

Do not infer a physical collision force from zero-valued message fields; force/depth remain unmeasured. Absence of other reported contacts is evidence limited to this sensor's covered bodies and interval, not a global collision-free claim. Post-release box/container contact must not be mistaken for arm-return collision.

After capture, restore the baseline diagnostic model configuration and stop the stack. Any lasting fix requires identifying the removed shape's intended geometry and whether attachment-interface filtering or follow synchronization is appropriate, while preserving payload avoidance of all other objects. This experiment cannot certify real payload dynamics or n=3 success.

## Pointers

- `docs/agents/eng/2026-10-08_1045_static-box-contact.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_contact_capture03/contact_tracking/contact_tracking.png`
- `docs/agents/reviews/2026-10-08_1004_st09-static-payload-contact-priority.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
