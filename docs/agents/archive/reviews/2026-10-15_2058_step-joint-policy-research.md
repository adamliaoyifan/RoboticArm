# 2026-10-15 -- STEP identity and joint policy research clarification

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Verified that STEP / ICRA 2026 / the Amazon Robotics coauthored ABB experiment
are one project. Clarified that local G1 uses EMS candidates, not trained
GOPT or STEP selection. Added a research proposal for joint grasp, placement,
and trajectory generation using search teachers, multi-objective scoring,
branch rollouts, data feedback, and a separate on-policy selection stage.
This is not a runnable dispatch plan and does not supersede M1.

Inspected source at research `7208b15df24766a0990897aaba66d77fca96e63f` and
workspace `a920f4bd0a1549447da059c5a62461d05095b35c`. Both workspaces had
pre-existing changes, including the M1 plan in the nested repo. Those edits
were preserved. Existing progress metrics are attributed, not remeasured.
Documentation-only verification: diff whitespace and local link checks.
No simulator, training, product motion, or benchmark was run.

## Pointers

- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
- `research/step-bpp-topk/docs/topk/UPSTREAM_AUDIT.md`
- `research/step-bpp-topk/docs/topk/NEXT_REQUIREMENTS.md`
- `research/step-bpp-topk/PROGRESS.md`
- https://step-packing.github.io/
- https://arxiv.org/html/2603.07800v1
