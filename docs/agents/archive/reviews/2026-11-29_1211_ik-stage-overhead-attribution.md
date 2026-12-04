# 2026-11-29 -- IK stage overhead attribution

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Re-decoded hashed original 10ms PrepareJointOperationV2 trace using frozen install. Matched each of 629 aperture_ik timing rows to exactly one session event and reconciled sums. 502 actual calls: stage150.405404s, producer28.726391s; 81 valid hits cost15.169563s; 46 suppressed attempts cost9.088447s. Thus145.937023s lies outside producer and inside dispatcher/session bookkeeping; native19.123040s is inside producer. Per-call outside-producer means rise0.043782/0.206099/0.321097/0.356287s across chronological quarters. Source places one full retained-object-graph _fit scan on each cache hit and two per new result, implying1131 scans within these dispatches for the observed no-eviction case. Strong candidate is growing recursive memory accounting, but no function-level CPU profiler was present, so do not claim exact145.937s all belongs to retained_size or rule out scheduling/GC. Work keys are generated before StageTimings.call for generic aperture IK and should not be included as an explanation of this particular timed interval. No queue wait inside interval. Existing verification.json remains unchanged and predates this additive artifact; original report not rewritten.

## Pointers

- `docs/status/evidence/planning_fallback_audit/20261129/ik_stage_breakdown.json`
- `build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_planning/luggage_planning/joint_operation/search_session.py`
- `build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_planning/luggage_planning/joint_operation/work_dispatch.py`
- `build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_planning/luggage_planning/joint_operation/joint_planner.py`
