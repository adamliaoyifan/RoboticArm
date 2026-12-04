# 自研 OCC 结构优化计划

- date: 2026-11-02
- author: eng / cursor / grok-4.7
- status: superseded
- dispatch_ready: false
- superseded_by: docs/plans/OCC_STRUCTURE_OPTIMIZE_R2_20261102.md
- baseline: `/tmp/elfin-occ-grid-acceptance-claude-g6` @ `a34472d0682f35172d1fc80a0cfb654a0b8ddc16`
- parent: OCC-QUERY-INDEX-20261025

本文件只定义结构优化的范围、顺序和验收。评审通过前不改产品代码，不领取实现任务，不启动 Gazebo。

## 1. 目标

在占用语义、表面合同和查询结果不变的前提下，拆开过宽的类，去掉没有调用方的第二套实现。行数下降是报告项，不是通过条件。

优化对象是上述基线里的自研网格，不是主仓库当前的 5 个文件，也不是 OctoMap 的 `uld_occ_observer`。

## 2. 本次不做

- 不修改 `placement_planner_node`、`solve_placement` 和 `ComputePlacementV2` 的请求字段。
- 不把 free-space 候选或二进制 OctoMap 接进放置求解。
- 不删除查询索引、距离查询、确认门、前提校验、证据锚点。
- 不改 log-odds 阈值、体素状态编码、表面状态词表（`occupied` / `free` / `unknown`）。
- 不改动正在进行的 free-space 实现工作树，不改写已领取的 OCC-FREESPACE-IMPLEMENT。
- 不在 `/tmp/elfin-occ-grid-acceptance-claude-g6` 里直接改。批准后从该提交另建工作树。
- 不把这套未合入主仓库的代码顺势合并进 master。

## 3. 已核对的事实

基线产品代码 29 个文件、11633 行。问题集中在两个类，以及同一条表面公式的两份实现。

`cargo_volume_mapper.py` 1973 行，同时做体素写入、表面打包、ROS 可视化和 rospy 参数发布。

- `integrate_points(..., _vectorized=False)` 的标量循环约 65 行。函数默认 `_vectorized=True`。基线内没有调用传入 `False`。`test_fusion_vectorization_oracle.py` 的两条路径都走默认向量化，没有覆盖这条标量循环。
- `integrate_depth_view` 自行循环 miss 更新，没有调用已有的 `_batch_miss_update`。两条路径都实现几何锁下的 miss、标签清零。
- `_frontier_indices_full` 是纯 Python 三层循环。产品统计走向量化 `frontier_count` 或查询缓存。标量循环保留给测试 oracle。
- `surface_contract_v2` 在列数组已经算完之后，用 Python 双重循环逐格换算容器坐标。
- `to_marker_array`、`to_octomap_msg`、线框和颜色约 400 行。调用方是 `scripts/ros1_reference/cargo_volume_mapper_node.py`。ROS2 `scripts/cargo_volume_mapper_node.py` 不调用它们。

表面列公式有两份，注释要求逐格一致：

- `cargo_grid_projection.surface_columns`：全图 oracle。
- `cargo_surface_projection.project_column_subset`：增量列子集，算术与 oracle 相同。

`occupancy_map_store.py` 1156 行，一个类包含幂等与前提、七种更新分发、确认采纳、查询索引生命周期，以及 `v1_surface_dict` / `v2_record` / `committed_dict` 三份投影。一次提交先调用 `surface_map_2d()`，再调用 `surface_contract_v2()`，冻进快照后，`v1_surface_dict` 再按同样的键抄出。

## 4. 方案

三个阶段按顺序做。前一阶段的行为 oracle 不过，不进入下一阶段。每一阶段只动本阶段列出的文件。

### 阶段 A：死路径与可视化边界

1. 在改产品代码之前，用基线进程生成冻结 oracle。用例固定为：空图、一次带原点的传感器命中、一次 `mark_placed_box`、一次 `integrate_depth_view`、一次 `unmark_placed_box`、一次 `reset`。每个用例保存体素状态字节、`frontier_count`、`surface_map_2d()`、`surface_contract_v2` 的规范 JSON。这批文件是后续阶段的对照，不由新代码重算后回写。
2. 删除 `integrate_points` 的 `_vectorized=False` 分支。深度视图的 miss 更新改为调用 `_batch_miss_update`，命中仍走现有的占用写入。`_raycast_indices` 在深度视图仍需要时保留；不再被标量积分单独占住。
3. 把 `to_marker_array`、`to_octomap_msg`、线框、颜色和 `publish_params(rospy)` 移出 `cargo_volume_mapper.py`，放到 ROS1 参考节点旁边的适配模块。ROS1 参考节点改为调用该适配模块。`cargo_volume_mapper.py` 不再导入 `visualization_msgs`、`octomap_msgs` 或 `rospy`。
4. `_frontier_indices_full` 留在阶段 A。它仍是查询测试的对照实现。阶段 A 不改查询索引。

### 阶段 B：表面公式只留一份

1. 全图 `surface_columns` 改为对全部列调用同一个列子集函数。`project_column_subset` 不再复制占用顶、状态、置信度和语义多数票的公式。
2. `surface_contract_v2` 用这份列结果做向量化换算。未知列仍是空值，置信度仍是 `unknown`；非未知列的高度仍是地板高度加上地板相对高度。`validate_surface` 继续在返回前执行。
3. `OccupancyMapStore` 的 v1/v2/committed 投影改为从已经冻结的快照字段生成，不再为了拼字典重新跑一遍 mapper 的逐格循环。快照里保存的浮点仍走现有的 `_freeze_norm`，不做额外量化。

### 阶段 C：拆 `OccupancyMapStore`

对外方法保持不变：`apply_update`、`snapshot`、`v1_surface_dict`、`v2_record`、`committed_dict`。内部分成四个模块，store 只做转发：

| 模块 | 职责 |
|---|---|
| 事务 | 幂等、前提、证据、`_mutate_locked` 的七种更新 |
| 确认采纳 | `_adopt_release`、`_adopt_after_removal`、迟到事实 |
| 快照 | 冻结、摘要、查询索引发布与失败关闭 |
| 投影 | v1、v2、committed 的字典组装 |

查询索引失败时的现有行为保持不变：已经写入的事实不回滚，查询侧进入不可用，直到显式 reset。

## 5. 验收

每一阶段都在新工作树里跑。对照的是阶段 A 开始前从基线生成的 oracle，不是阶段结束后重新生成的文件。

行为门，三阶段都是 AND：

- 六个冻结用例的体素字节、`frontier_count`、`surface_map_2d` 规范 JSON、`surface_contract_v2` 规范 JSON 与阶段 A 的冻结文件一致。
- 下列测试通过：

```text
python3 -m pytest -q --tb=line \
  src/luggage_perception/test/test_fusion_vectorization_oracle.py \
  src/luggage_perception/test/test_depth_view_rays.py \
  src/luggage_perception/test/test_cargo_grid_projection.py \
  src/luggage_perception/test/test_cargo_surface_projection.py \
  src/luggage_perception/test/test_cargo_map_commit_contract.py \
  src/luggage_perception/test/test_cargo_map_confidence.py \
  src/luggage_perception/test/test_frame_migration_map.py \
  src/luggage_perception/test/test_cargo_map_query_contracts.py \
  src/luggage_perception/test/test_cargo_query_indexes.py \
  src/luggage_perception/test/test_occupancy_map_store.py \
  src/luggage_perception/test/test_occupancy_map_store_anchor.py \
  src/luggage_perception/test/test_occupancy_map_store_confirmation.py \
  src/luggage_perception/test/test_occupancy_map_store_projection.py \
  src/luggage_perception/test/test_occupancy_confirmation.py
```

阶段 A 额外门：`cargo_volume_mapper.py` 的源码不包含 `visualization_msgs`、`octomap_msgs`、`rospy`。ROS1 参考节点仍能调用移出的可视化函数。这是导入边界检查，不能代替上面的行为门。

阶段 B 额外门：全图投影与按全部列调用列子集函数的结果，在六个冻结用例上一致。未知列的 v2 高度字段是 JSON `null`，不是 `0`。

阶段 C 额外门：节点现有调用的四个公开方法签名不变。构造一个查询索引失败的用例，事实写入成功，查询结果为不可用，地图修订号保持这次写入之后的值。

报告项，不作为通过或失败：

- `cargo_volume_mapper.py` 的目标是不超过 1300 行。
- 事务模块的目标是不超过 500 行。
- 给出三阶段前后的产品文件数和物理行数。达不到目标行数，只要行为门通过，阶段仍然通过。

不跑 Gazebo，不跑 O5–O9，不改分辨率和阈值。

## 6. 请 Codex 决定的点

1. 基线是否就用 `a34472d0682f35172d1fc80a0cfb654a0b8ddc16`。主仓库没有 store 和查询栈，不能把主仓库当作这三阶段的代码基线。
2. 阶段 A 删除标量积分分支是否接受。前提是冻结 oracle 在删除前生成，并且现有向量化测试不再被当成标量对照。
3. ROS1 可视化是移到适配模块，还是连同 ROS1 参考节点一起标成不维护。本计划推荐移出，不在本轮删除参考节点。
4. 阶段 C 的四个模块边界是否足够。公开方法若需要改名，本计划不覆盖，应另开合同。
