# 2026-10-17 -- Native baseline response and replay cleanup

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Prior turn clarified the transform contract but did not advance acceptance; this continuation produced new native baseline failure evidence and fixed replay diagnostics. Product 507758a1 adds actual production ComputePlacementV2 then Select using the captured actual attachment, explicit atlas-disabled fixture policy, and second-box occupied map. Baseline01 client timed out without final response; its owned process was terminated after capture. This turn verified domains 7/8 empty before repeating and retained the original failure artifacts.

Commit 3f39d09f adds a five-second diagnostic response grace without changing server planning budget, exception/shutdown thread dumps, and bounded exit for unfinished callbacks after owned MoveIt cleanup. Native baseline02 on this clean revision received full server/client responses after approximately 58.65 seconds of Select. It generated 519 slots and returned PLANNING_BUDGET_EXHAUSTED. The subsequent baseline-context audit raised NumPy truth ambiguity, preserved in result.json and thread capture. Commit 6d75b9f5 fixes that comparison using normalized ROS fields. Offline CDR audit verifies all 15 physical/context checks, plus a changed-dimension negative control; response success=false and budget-exhausted reason are authoritative. Syntax and diff checks pass. No extra live run spent on comparison-only repair.

The callback executor shut down successfully, owned MoveIt group stopped, replay exited 1 and final domain guard was empty. This covers normal callback shutdown after terminal response, not the unfinished-callback emergency exit branch. No simulation or motion started. One diagnostic sample is neither feasibility proof nor paired performance evidence. F1 fixed-goal acceptance clarification, F2 actual deployment inputs, F3 frozen repeated functional campaign and performance matrix remain incomplete; goal stays active.

## Pointers

- `docs/status/evidence/placement_prior/g1/baseline_native02/manifest.json`
- `docs/status/evidence/placement_prior/g1/baseline_native02/offline_response_audit.json`
- `docs/status/evidence/placement_prior/g1/baseline_native02/consumer_boundaries/boundaries.jsonl`
- `docs/status/evidence/placement_prior/g1/baseline_native01/forced_teardown.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_route_replay.py`
