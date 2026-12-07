# 2026-12-07 -- ST-3C shared launch and dual-mode evidence

- role: eng
- agent: codex
- model: gpt-6-astra
- cli: codex
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3C
- base_revision: 590851b78a92fe429976f279858c91beeedab86a
- started_at: 2026-12-07T18:16:45+08:00
- completed_at: 2026-12-07T18:24:00+08:00

## Summary

Shared map composition uses C++ direct LiDAR with queues 8/8, conditional depth,
and standalone map/pick launch entries. Orin includes the shared pickup chain.
Simulation capture drops the retired intermediate cloud. Hardware supports all
three map sources; existing RGB-D callers retain zero mask padding. Explicit
padding overrides remain supported. The judge selects legacy or direct contracts
from launch.json, validates scan timestamp bounds and rejects orphan slices.

## Requirement

ST-3C only, plan ca8c67aa; user assigns full build/install verification to
cursor/grok-4.7 TEST-3C. No Gazebo, worktree, ST-3D or unrelated note edits.

## Changed

- Mapping composition, standalone launch and CMake launch installation.
- Perception pick_observe/Orin launch and LIDAR_FRONTEND documentation.
- Gazebo operation composition, source selection, sim args, capture subscriptions and tests.
- Hardware packing composition and source matrix tests.
- Production evidence judge, capture topics, install resource checks and tests.

## Verification

159 targeted tests passed (one pre-existing xacro deprecation warning).
All five changed test files were exercised with /usr/bin/python3 after sourcing
scripts/setup/env.sh. Source packages precede installed copies in PYTHONPATH;
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 avoids unrelated launch_testing collection.
Initial environment/collection failures and the repaired missing imports in new
launch tests are retained in the evidence directory. Final log: pytest_verified.log.
Historical obs_lidar_only_stage2_01 entry-survey replay: PASS, no reasons.
git diff --check passed. Full build/check_install and independent verification
remain TEST-3C scope per explicit user instruction.

Global agent contract check has these pre-existing failures, left untouched:
- docs/agents/eng/2026-11-27_1706_capacity-geometry-integration.md: missing valid status.
- docs/agents/eng/2026-12-02_0040_optimizer-budget-progress.md: missing valid status and completed_at.
- docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md: missing role, status, agent, model, cli and Summary.
- docs/agents/discuss/2026-12-01_1700-placement-efficiency.md: invalid filename convention.

## Result

Implementation and targeted sanity pass; exact implementation commit is recorded
by agent_complete.sh in the authoritative thread after committing this note.
No claim of full build/install acceptance or live performance improvement.

## Pointers

- docs/agents/discuss/2026-12-07_1653_lidar-stage3-st3c-dual-launch-evidence.md
- docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md
- docs/status/evidence/lidar_stage3/st3c_sanity/
