# 2026-10-19 -- Dense accessibility reward discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Height change is ambiguous: temporal mean-height increase is largely volume
at fixed footprint, while spatial height variation measures roughness.
Neither certifies future access. Recommend cheap, normalized height-map
roughness as an auxiliary feature, alongside a bounded fixed probe library
of representative box sizes, orientations and insertion corridors. Evaluate
remaining collision-free target configurations, separating positions consumed
by the newly placed box from still-free positions whose approach is blocked.
Probe paths are approximations unless full arm/tool/payload checks run;
unknown probe outcomes must not silently become reachable or unreachable.

Use dense confirmed-volume reward plus optional potential-based shaping
gamma*Phi(next)-Phi(current), with fixed state potential and matching discount.
For finite episodes terminal potential must be handled (zero on true terminal
states); time-limit truncations are not automatically task termination.
Policy-invariance theory does not guarantee convergence or proxy correctness
in this approximate partially observed application. Actor-critic can bootstrap
intermediate updates; full/meaningful sequence outcomes remain needed to
validate long-term claims. Suggested metrics are a design hypothesis, not
measured results or a runnable eval plan. No code or experiment executed.

## Pointers

- `docs/agents/reviews/2026-10-19_1507_placement-reward-discussion.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
- https://people.eecs.berkeley.edu/~russell/papers/icml99-shaping.pdf
