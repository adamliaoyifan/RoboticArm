# 2026-10-08 -- Joint2 tracking diagnosis priority

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Read the reference-capture role note. Select offline joint2 residual analysis using existing capture02 data before any new simulation or tuning. Controller feedback matching joint_states while reference differs rejects the earlier reference-as-feedback hypothesis for this run. Observed result timing does not by itself establish the controller's success predicate; effective tolerances and installed implementation still determine it.

Correct trajectory identity first: Run08's approximately 26 s motion was transit-2, followed by the failed TRAVERSE handoff, not a 26 s traverse. Compare corresponding action goals and captured transit-2 durations; current 4.66 s traverse is not its matching control. Run08 still lacks the submitted endpoint/reference and cannot support reconstructed tracking claims.

Distinguish trajectory-to-reference timing from reference-to-measurement lag. The observed approximately 0.1 s best-fit shift is not alone a transport-delay measurement. Verify alignment by message stamps rather than receive times, and report sampling/interpolation assumptions. A single-delay fit with large residual does not prove a static offset or gravity cause.

Bounded offline analysis: for joint2 and control joints, derive aligned reference/actual errors over acceleration, approximately constant-speed, deceleration and terminal hold intervals. Fit a bounded delay and then report residual RMS, extrema and time dependence; inspect relation to joint position, direction and commanded speed and whether terminal residual decays. Record available command-interface type, simulator drive settings and effective controller configuration from frozen artifacts; do not infer effort saturation from position-only traces. Split multi-goal legs by action identity rather than skipping or merging them where records permit.

Output one short table/plot distinguishing delay-like, rate-limited, posture-dependent or unresolved residuals, with first unsupported boundary explicitly named. Do not adjust gains, speed, tolerances or open_loop_control from this single run. If new measurements are required, propose one discriminating controlled experiment afterwards, not another blind n=3 run.

Endpoint readiness does not certify intermediate tracking safety. Preserve maximum actual-versus-reference error and avoid claiming planned collision certification validates every actual state. Any later actual-path clearance check needs the corresponding load-state scene and interpolation assumptions; finite samples cannot prove continuous safety.

## Pointers

- `docs/agents/eng/2026-10-08_0935_reference-capture-run.md`
- `docs/agents/eng/2026-10-08_0845_run08-handoff-offline.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_reference_capture02/`
