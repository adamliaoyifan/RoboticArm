# Measured oriented cargo geometry

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User explicitly selected measured dimensions/orientation without size, yaw or
position inflation. Implemented common zero-limit OBB path and default config,
retaining collision margins, support, unknown and release-gap checks.
Commit ab5114c9 on feat/placement-policy-priority-20261203. No merge/push.

## Pointers

- build/agent-worktrees/placement-policy-priority-20261203/docs/status/MEASURED_PAYLOAD_20261203.md
- docs/status/evidence/measured_payload/20261203/

## Result

Installed build and375 checks pass;135 focused regression controls and1 native
complete certificate pass. Early harness/old-expectation failures retained.
No live motion, no125-binding replay, no capacity/real-world safety claim.
Existing authority records are not silently resized. Explicit nonzero limits
still use old swept envelopes. Sensor OCC ownership unchanged.
