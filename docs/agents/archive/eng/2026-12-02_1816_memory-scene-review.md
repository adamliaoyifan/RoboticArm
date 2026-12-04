# Memory retention and collision scene reconstruction review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed supplied failure analysis against isolated canonical source. snapshot_joint_path_node creates PlanningScene(model_) and applies full scene per request; this is runtime collision-world reconstruction, not compilation. IncrementalMemory charges immutable payload plus per-object index nodes: cannot attribute all remaining total to payload. bytes(existing_bytes) alone does not establish a new allocation. Fixed failed process object graph cannot be reconstructed exactly from manifests after exit without a heap artifact; any replay reconstruction must be labeled separately. Prioritize bounded first-root/exclusive/shared attribution, consumer lifetimes and scene interning, then exact-key native world reuse; no cache-cap increase or safety-validity reuse across scene identities.

## Pointers

- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_planning/luggage_planning/joint_operation/incremental_memory.py`
- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_planning/src/snapshot_joint_path_node.cpp`
- `docs/status/evidence/unified_envelope_1cm/20261202/preparations01/adjudication.json`
