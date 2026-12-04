# 2026-10-08 -- Reference capture before tracking diagnosis

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Read the handoff implementation note. Choose one focused non-scored capture at the corrected controller_state topic as the first measurement step of the joint2 lag investigation. Do not tune the controller or launch n=3. Review decision only; no simulation or runnable owner dispatch performed here.

Use frozen installed revision 94a320a (record exact HEAD and dirty state) and the same deploy carryon n=1 rehearsal profile as handoff_verify01. Before motion, require actual advancing controller_state messages with all six joint names, reference and feedback fields, and fresh joint_states; a publisher count alone is insufficient. Keep controller tolerances, start gate, wait policy and scene unchanged. If capture readiness fails, fix instrumentation before consuming the diagnostic motion run.

Record submitted trajectory and time_from_start, action acceptance/result with ROS and monotonic receipt times, controller reference/feedback/error, independent joint_states position/velocity, and handoff samples. Cover the motion and at least the result-to-ready-or-timeout interval; do not stop capture at success. Preserve summary and process-exit status separately, including rc134 diagnostics if it recurs; teardown must remain externally assured.

Minimum usable sample: one completed PORTAL_TRANSIT to TRAVERSE handoff with both streams spanning the action result and convergence window. Otherwise tracking diagnosis is not_evaluated; do not repeat full runs blindly. Report maximum per-joint reference versus independent measured position error, error at result, time from result to first in-tolerance sample, time to held-ready, wait-loop duration and feedback-reference difference on aligned timestamps. Observed drift thresholds describe evidence, not new safety acceptance limits. If the 26 s Run08 motion is absent, explicitly leave that case unverified.

Interpretation: controller feedback tracking reference while independent position lags supports investigating installed open-loop state semantics. Lag between commanded trajectory and reference instead points to command timing/interpolation. Meaningful reference-versus-physical-position lag requires execution/plant diagnosis before any claim that endpoint waiting fixes swept-path safety. Idle equality alone proves neither mechanism.

Finite-difference stillness is justified as an additional conservative check when reported velocity is unreliable, but both conditions can cause false refusals if velocity remains noisy. Do not silently remove either in this run. Window net displacement alone can hide oscillations; preserve the existing oscillation test and ensure it exercises position-derived stillness, not only the reported velocity field.

PD failures remain unattributed until baseline IDs/errors are compared. This diagnostic is not S6/S7 acceptance. A successful task summary does not make an abnormal driver exit a clean lifecycle pass.

## Pointers

- `docs/agents/eng/2026-10-08_0905_handoff-wait-impl.md`
- `docs/agents/reviews/2026-10-08_0844_st09-handoff-wait-decision.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_handoff_verify01/`
