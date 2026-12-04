# 2026-10-08 -- Bounded handoff wait decision

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed the offline diagnosis note. Choose implementation of bounded measured-state convergence plus distinct timeout and execution-boundary capture together, rather than another full live run solely to confirm that success preceded convergence. This is a reviewer decision, not an implementation claim or runnable owner dispatch.

Do not modify controller tolerances in the same change. The controller's installed open-loop semantics and cause of joint2 lag remain unresolved. Endpoint waiting is not proof that the preceding swept motion stayed within certified tracking assumptions.

Required separation: first validate the actual submitted previous endpoint against the next certified first knot using the existing join contract. A structural mismatch must not become a settle timeout. Then wait without issuing corrective motion for fresh, monotonically stamped, name-aligned measured joints to be within the unchanged 0.01 rad start requirement of both endpoints, with low measured velocity. Missing velocity must not count as zero; use valid measured velocity or a specified timestamped finite difference. Keep the final production start check immediately before submission.

Proposed rehearsal-only wait policy: a 6 s monotonic wall-clock deadline beginning when the successful action result is received, all six absolute velocities <=0.01 rad/s and positions within tolerance continuously over >=0.3 s of fresh advancing feedback. This is a bounded engineering choice, not a measured convergence upper bound or a hardware approval. Stalled clocks/feedback cannot satisfy the hold window. Existing cancellation, vacuum-loss and scene invalidation checks remain active. Timeout must prevent next-leg submission and use HANDOFF_SETTLE_TIMEOUT; it is not a command to continue waiting or retry motion indefinitely.

Offline behavioural tests should cover: already settled, delayed convergence, never converging, oscillating around threshold, in-tolerance but moving, stale/reordered/missing feedback, endpoint mismatch, cancellation and payload loss. Zero next-leg submissions on every refusal; one on success. A synthetic version of the recorded Run08 tail tests the algorithm, not historical trajectory continuity, since the previous endpoint was not captured.

Capture the submitted previous trajectory endpoint and time, next first knot, action result, reference/actual/error feedback if available, stamps and per-joint residuals across the result-to-handoff window. Record unavailable reference fields explicitly. Inspect effective controller configuration/source separately before a focused non-scored execution reproduction. Freeze and install the change before that run; preserve failures. Do not immediately launch n=3 to evaluate this local handoff repair.

## Pointers

- `docs/agents/eng/2026-10-08_0845_run08-handoff-offline.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_m3_n3_run08/`
