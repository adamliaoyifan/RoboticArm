# 2026-10-22 -- Attachment geometry G4 progress

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

User-authorized G4 claimed. Plan frozen at 6d9ee6dc in integration worktree. Added immutable geometry foundation and four passing behavioural tests; full transport, planning cleanup and closed-loop evaluation remain incomplete. No sim launched and zero evaluation attempts consumed. The v2 backend independently confirms nominal scene geometry; earlier legacy v1 citation alone was insufficient evidence for online behaviour.

## Pointers

- docs/agents/discuss/2026-10-22_2028_attachment-geometry-g4.md
- /tmp/elfin-master-pack-baseline-g3/docs/plans/ATTACHMENT_GEOMETRY_G4_20261022.md
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/PROGRESS.md

## Boundary wiring progress

AttachmentGeometryV2 transport, attachment policy and scene output wired;
capacity client and selector consume frozen output. Removed selector margin
loading/reconstruction and late slot-envelope diagnostic gate. Focused source
regression: 161 passed (1.33s), including real ROS serialization, physical follow,
capacity centre conversion and certification identity. Shared slot alias bug
reproduced and fixed with independent immutable input conversions; failure logs
retained. Full installed build/caller audit/evaluation still pending. No Gazebo
launched, zero suite attempts consumed. See G4 PROGRESS.md for exact commands.

## Two-attempt result and remaining scope

Evaluation revisions d9050946 and6ebaac7c; evidence commit c3dc2e59. Both suites
attempted/picked1, packed0, ended PLANNING_BUDGET_EXHAUSTED. Slots119/650 and122/650;
Select178.258s and177.586s; six ATTACHMENT_EXPIRED rows each, zero certified routes
and zero carry outputs. live_01 has incomplete scene capture; repaired before
live_02, whose complete scene/request/response decode and geometry identity audit
passed. Full262MB artifacts copied to primary and SHA256 inventory verified.

Not complete: final source audit found two anchor_plan calls still use nominal
box height (route_producer.py885/909). User requires discussion after two blocked
suites; no third run or further product changes made. Goal/thread remain open;
no agent_complete pass claim. Sim/bridges/drivers clean per teardown audit.

Pointer: docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/REPORT.md
