# 2026-09-29 -- Frame migration and pending-work merge order

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

建议先固定待合入工作的可恢复提交边界，再按坐标耦合程度合入；不能把保存工作、
合入 master、启用新契约当成同一动作。用户本次询问顺序，未授权实际合并；没有
切分支、暂存、提交、合并或变更生产行为。

## Observed state

- 当前 checkout 是本地 `master`，HEAD 为
  `89b7a0032b84844522d38bbb419693a5705f415a`。离线契约基线已在本地 master，
  不是待合入功能分支。未检查远端同步状态。
- 其他功能仍有大量 tracked dirty 与 untracked 文件，以及未合入的本地分支；
  没有逐分支评估或声明任一分支可合并。
- 当前 inventory 的 sources 中有 13 个路径不在 git index：
  `scripts/build_reachability_atlas_humble.py`,
  `scripts/select_place_path_probe.py`, `src/luggage_msgs/srv/SelectPlacePath.srv`,
  `src/luggage_planning/luggage_planning/atlas_runtime.py`,
  `src/luggage_planning/luggage_planning/grid_path_search.py`,
  `src/luggage_planning/luggage_planning/offline_ik.py`,
  `src/luggage_planning/luggage_planning/path_candidates.py`,
  `src/luggage_planning/luggage_planning/place_selection_client.py`,
  `src/luggage_planning/luggage_planning/reachable_graph.py`,
  `src/luggage_planning/luggage_planning/reachable_task_grid.py`,
  `src/luggage_planning/luggage_planning/trajectory_selector.py`,
  `src/luggage_planning/scripts/build_ikfast_task_grid.py`,
  `src/luggage_planning/scripts/trajectory_selector_node.py`.
- 因此此前 50/50 + 15/15 是共享 dirty workspace 的基线结果，不能声称干净 master
  已具备这些依赖。源码指针严格检查会在缺少这些路径的 checkout 中报错；这不是
  已完成运行迁移的证据。后续必须在包含明确功能提交的干净集成 checkout 重跑。

## Recommendation

1. 由工作所有者把当前工作按功能保存在分支提交，记录依赖和测试范围；这一步是
   留存基线，不是宣称可上线。不把多人工作树整体无差别提交或清理。
2. 保留已提交的 staged-v2 契约基线，当前运行仍按明确旧契约解释；新功能评审从
   现在起对照该契约，不再增加新的隐式帧约定。
3. 与帧无关且独立通过验证的改动，可先合入 master，不需要等待所有接口迁移。
4. 新 selector、路径/atlas、SlotSpec 等强耦合功能，在功能/集成分支内先完成该条
   producer → adapter → consumer 链的契约接入、数值转换和行为验证，再作为闭合
   单位合入 master。无法一次更新所有调用者时使用有版本的显式适配器；禁止在同名
   裸 Pose 上静默改变语义。
5. 已有功能的迁移分小链完成：契约/消息绑定与完整 pose 边界、atlas 认证、z 数据
   表示等按依赖推进。不是先把全部已知帧冲突合进 master，再统一修，也不是等全部
   24 个边界完成后才允许任何无关改动合入。
6. 最终以干净 checkout 的构建、行为检查和实际接口证据决定合入/启用；本次没有
   给具体待合入分支作此认证。

## Verification

Read-only `git branch --show-current`, bounded status/recent commits and
`git branch --no-merged master`; compared inventory sources with `git ls-files`.
No builds, simulation or functional reruns were needed for this ordering advice.
`git diff --check` and the global agent-contract check are run after the note;
the latter retains the 11 unrelated pre-existing failures listed in the prior
baseline summary. No global documentation-compliance claim.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/frame_interfaces.json`
- `docs/status/evidence/frame_contracts/summary.md`
- `docs/agents/reviews/2026-09-29_1508_frame-migration-scope.md`
