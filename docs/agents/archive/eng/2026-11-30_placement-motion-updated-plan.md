# 2026-11-30 -- Updated placement and motion planning proposal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Planning-only synthesis requested by user; no runtime changes or experiment dispatch. Baseline feature revision4b1487d5, frozen runtime1dcc5276. Prioritize compact packing and useful remaining space, preserve EMS/EP and current layout scoring for the first controlled generation. Introduce bounded batches of geometry-admitted placements, ordered bounded motion attempts, request-scoped shared results, and first fully certified return. Separate implementation overhead, stopping-policy changes, candidate selection, backend choice and aperture-route changes in experiments. EIT*/RRTConnect are primary algorithm comparison; cross-request Thunder and GPU are deferred.

The full updated proposal is supplied in the user-facing response for this turn. Proposed experimental defaults (not measured optima):8 placements per batch;64 raw proposal combinations or5s generation slice;20s first candidate slice and40s second slice under existing1200s request ceiling and32/64/32 caps;2s path simplification allowance within that ceiling. Current horizontal operation orientations only. Never treat caps/timeouts as infeasibility. Reuse partial witnesses, retain exact input identity, validate complete operations, preserve raw joint winding. Open-route variants are experimental; no unverified changes to safety/contact semantics.

## Pointers

- build/agent-worktrees/retire-segmented-routing-20261129/docs/status/TRAJECTORY_BACKEND_RESULTS_20261130.md
- docs/agents/eng/2026-11-29_2308_trajectory-backends-resume.md
- docs/status/evidence/trajectory_backend_experiments/20261129/resume01/
