# Placement decision evidence collection plans

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested P0-P2 O/sub-O/KR collection plans for improvement-budget cost
and compactness. Commit dfac5fb3 adds two plans plus common input/clock/storage
contract on feat/placement-policy-priority-20261203. Timing has28 required
metrics; compactness27. KR acceptance measures completeness, not speed claims.

## Pointers

- build/agent-worktrees/placement-policy-priority-20261203/docs/plans/PLACEMENT_COLLECTION_CONTRACT_20261203.md
- build/agent-worktrees/placement-policy-priority-20261203/docs/plans/PLACEMENT_IMPROVEMENT_COLLECTION_20261203.md
- build/agent-worktrees/placement-policy-priority-20261203/docs/plans/PLACEMENT_COMPACTNESS_COLLECTION_20261203.md

## Result

Defined finite input matrices, methods, thresholds, missing-data outcomes,
replay tool limits, dump windows/quotas, GT separation and conditional shared
live capture without extra observation actions. All55 metric IDs and local
links checked; whitespace check passes. Initial ID-check regex treated Chinese
characters as word boundaries incorrectly; corrected ASCII boundary check.
No new experiment, instrumentation or product change; no merge/push.
