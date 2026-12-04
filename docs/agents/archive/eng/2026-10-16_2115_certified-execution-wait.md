# 2026-10-16 -- Certified execution duration mismatch

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress: fresh_views_cycle02 at 9ded82e3 generated an eight-edge certified route and adopted noncentral prior C054_048, but transit failed after a 60-second client wait. Exact submitted trajectory duration was 117.295207 seconds; controller accepted it. Fresh observation was not reached. Repair d29aa608 uses trajectory duration plus existing response overhead for certified place legs, shared with observation execution, and refuses invalid timing before submission. Submitted-leg traces now record the wait budget. Updated handoff fixtures to carry actual timed trajectories; restored two missing base hooks in payload-flow fixtures. 50 focused behavioural tests and package build pass. Full simulation of the repair remains outstanding. Own stack stopped and domain residuals empty. Per-trial replay reports incomplete capture; exact trajectory, acceptance logs and bag suffice for this timeout diagnosis, not a complete replay claim. F0-F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/fresh_views_cycle02/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle02/cycle/trials.jsonl`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle02/launch.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- Isolated worktree commit `d29aa608`.
