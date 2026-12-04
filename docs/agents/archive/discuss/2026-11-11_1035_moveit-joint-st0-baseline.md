# 2026-11-11 -- moveit-joint-st0-baseline

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-0
- depends_on: none
- revision: e7d9a0a1
- generation: 1
- plan_revision: e7d9a0a1
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 10:35 -- codex/gpt-6

User authorized stages 0-4. Execute ST-0 source/install/scene-atlas audit and deterministic baseline capture under the frozen plan; absent atlas gives no prior. Do not claim later performance or live completion.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `docs/plans/MOVEIT_ATLAS_GRASP_CLOSED_LOOP_20261111.md`

## Open

- User authorized stages 0-4. Execute ST-0 source/install/scene-atlas audit and deterministic baseline capture under the frozen plan; absent atlas gives no prior. Do not claim later performance or live completion.

## Claim -- eng/codex -- 2026-11-11 10:36 -- codex/gpt-6

- started_at: 2026-11-11T10:36:13+08:00
- claimed_generation: 1
- claimed_plan_revision: e7d9a0a1
- claimed_dependencies: none


## Progress -- eng/codex -- 2026-11-11 16:15 -- codex/gpt-6

User confirmed deployment cleanup complete and requested current-state audit,
then frozen resampling. Frozen exact source/model/mesh/config inputs at
`docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/deploy_freeze_01/manifest.json`.
Current source and old install scene differ; a fresh isolated description install
is used. RSP and MoveIt actual model bytes match frozen URDF and SRDF, full native
world snapshot contains airport_container_real and robot_pedestal. Sampling is
empty-load, 0.15m/four directed yaw/three branches, no Gazebo or controllers.
Shared deploy_profile cleanup accidentally blacklisted current scene; restored
original two simulation names and checked all three resolver behaviors. Other
shared edits remain untouched and unstaged.

Acceptance before qualification: existing exhaustive FK limits <=2mm/0.02rad;
all finite stored contact/transit seeds independently native bounds/collision
checked in original frozen static scene, one deterministic AND over states;
each directed yaw has at least one passing witness else not_evaluated. This is
proposal qualification only, not load/whole-chain certification or reliability
estimation. Preserve original atlas, scene CDR, exact original native requests /
responses and failure summary; <=256MiB. Native verification uses same captured
URDF/SRDF on domain176 after sampling stack teardown, no global scene writes.

## Progress -- eng/codex -- 2026-11-11 16:20 -- codex/gpt-6

Frozen current-source resampling and qualification passed: 5600 cells, all 12098
stored states FK/native bounds/collision checked. New artifact paired replay
actually used both seeds and checked a 33-state native connection. Full exact
source/model/scene/request-response evidence under deploy_freeze_01. User resolved
1.5m versus 1.059m conflict in favor of current source; AGENTS updated accordingly.
See docs/agents/eng/2026-11-11_1620_deploy-update-frozen-atlas.md. No execution,
carrying-operation or latency improvement claim. Broad ST0/ST3 remain open.
