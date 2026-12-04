# Switchable placement priority implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User authorized new placement ordering and one-switch old/new selection.
Implemented in isolated feat/placement-policy-priority-20261203, base f9370ad9,
commits08d7f22a and3e4bf54a.
Legacy remains default; no safety or resource limit change. Finite installed
behavior tests and build identity required; no capacity claim without live data.

## Pointers

- build/agent-worktrees/placement-policy-priority-20261203/docs/plans/PLACEMENT_PRIORITY_20261203.md
- docs/status/evidence/placement_priority/20261203/

## Result

- Installed regression165/165; native IK/connection/complete certification1/1;
  install source/byte checks375/375. No task-owned processes remain.
- Default legacy, opt-in operation_placement_policy:=priority; canonical/batched
  required. No running simulation changed, no merge/push or capacity claim.
- Evidence closure.json binds final source hashes, revision and test receipts.
- Full implementation and switch instructions:
  build/agent-worktrees/placement-policy-priority-20261203/docs/status/PLACEMENT_PRIORITY_20261203.md
