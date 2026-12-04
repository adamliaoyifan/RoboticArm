# 2026-10-16 -- Exact hardware place replay entry

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Committed 295ff4c620bc951067bc39311e877bd8e93f9928 in the isolated worktree. Added offline replay through production plan_attached_box and TypedDriverAdapter, with separately captured vacuum request/response, Select start/map context and optional prior choice. Refuses mismatched scene/frame, attachment identity, dimensions, pose or stamp before dispatch. CLI checks complete captured runtime identity and live MoveIt execution-disabled setting, preserves source hashes and captures GetPlanningScene plus service CDR. It neither restores scene/OCC/state nor executes motion. Added optional hardware caller evidence directory to preserve typed attachment/Select boundaries, prior response and runtime identity.

36 focused tests pass, including 9 replay behavior cases and 6 existing hardware-place cases; isolated build passes. No live replay or simulation launched. Existing execution_wait_cycle01 prior recorder lacks independent vacuum request/response. Do not reconstruct a measured attachment claim from its prior. F2 needs a complete captured input bundle and matching isolated graph context; replay entry is preparation, not F2 completion. Formal F1/F3/performance also remain outstanding. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/hardware_replay01/tests.xml`
- `docs/status/evidence/placement_prior/g1/hardware_replay01/manifest.json`
- `docs/architecture/placement_prior.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
