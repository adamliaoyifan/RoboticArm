# 自研 OCC 结构优化计划（R2）

- date: 2026-11-02
- author: eng / cursor / grok-4.7
- status: approved
- dispatch_ready: false
- supersedes: docs/plans/OCC_STRUCTURE_OPTIMIZE_20261102.md
- review: docs/agents/reviews/2026-11-02_1747_occ-structure-optimize-review.md
- baseline: `/tmp/elfin-occ-grid-acceptance-claude-g6` @ `a34472d0682f35172d1fc80a0cfb654a0b8ddc16`
- parent: OCC-QUERY-INDEX-20261025

本版结构方案及验收口径已由 Codex 按用户要求定稿。验收以 `docs/plans/OCC_STRUCTURE_OPTIMIZE_ACCEPTANCE_20261102.md` 为准；下文与其冲突的早期描述由该文件取代。`dispatch_ready=false` 表示尚未创建并绑定具体实现任务，不表示仍待用户决定验收口径。本次不实施，不启动 Gazebo，不跑 O5–O9。

双后端接入要求仍有效（`docs/agents/reviews/2026-11-02_1626_occ-dual-backend-integration-intent.md`）。本计划只整理自研网格的结构，不改表面词表，不把任一后端接进 `ComputePlacement`。

## 1. 对上一版的修正

- 标量分支有测试调用。`test_fusion_vectorization_oracle.py` 的 `test_scalar_and_vectorized_deltas_match` 用变量传入 `_vectorized=False`。同文件里另有默认向量化对向量化的旧对照，不能把整文件说成没有标量调用。
- 不新建 ROS1 适配模块。删除已退役的 ROS1 参考节点和只为它服务的可视化、参数发布。
- 不把 `surface_columns` 和 `project_column_subset` 互相调用。共同算术抽到第三个纯计算模块。
- store 已经把 `projection=base` 传给 `surface_contract_v2`。v1/v2/committed 的列表重建是为了隔离调用者修改，不当作可删冗余。
- store 继续拥有事务锁、可变状态和提交顺序。不预设拆成四块，也不把 store 改成纯转发。
- 六个冻结用例只作冒烟。隐藏状态和多步序列另列。
- `_frontier_indices` 在没有 query owner 时回退 `_frontier_indices_full`，`frontier_centroids_world` 调用它。ROS1 可视化删除之后再全仓核对，不凭注释把它移进测试。
- `CargoVolumeMapper` 收到 1300 行只是第一轮清理里程碑。300–500 行是普通模块的审查提示，超过约 800 行要说明职责。行数不是通过条件。禁止靠删注释、压缩语句或动态转发达标。移动代码不算净删除。

## 2. 本次不做

- 不修改放置求解和 `ComputePlacementV2` 的请求字段。
- 不删除查询索引、距离查询、确认门、前提校验、证据锚点。
- 不改 log-odds 阈值和体素状态编码。
- 不改正在进行的 free-space 实现，不在基线工作树里直接改。批准后从该提交另建一个工作树，按阶段提交。
- 不把未合入的查询栈合并进 master。
- 不把 `to_octomap_msg` 当成独立 OctoMap 后端删除。它只是自研网格的显示导出。

## 3. 实施顺序

一个工作树、四个阶段。前一阶段的本阶段验收不过，不进入下一阶段。影响语义或输出的修改重跑受影响的证据，不用旧 SHA 给新实现背书。

对照由基线进程在产品改动之前生成，生成器可以先单独提交。产物只读，后续阶段不得回写。

### 阶段 1：删除退役 ROS1 链

先做纯删除，不跟 miss 路径合并混在同一次验证里。

删除前在新工作树写出调用清单，至少覆盖 launch、`install(PROGRAMS)`、测试和脚本。基线上已经看到：

- 安装项是 `src/luggage_perception/CMakeLists.txt` 的 `scripts/cargo_volume_mapper_node.py`。`scripts/ros1_reference/cargo_volume_mapper_node.py` 不在安装列表里。
- 该方法的产品调用在 ROS1 参考节点：`publish_params`、`to_marker_array`、`to_octomap_msg`。
- `src/luggage_bringup/launch/active_loading.launch` 第 263 行仍启动同名 `cargo_volume_mapper_node.py`。`interior_exploration_gazebo_smoke.launch` include 了这份 launch。`luggage_bringup` 是未移植的 ROS1 入口。

删除：

- `src/luggage_perception/scripts/ros1_reference/cargo_volume_mapper_node.py`。
- 清单确认后、只被该节点使用的 mapper 方法：`to_marker_array`、`to_octomap_msg`、`publish_params`，以及只被这些方法使用的 `_make_color`、`_append_line_marker`、`_append_cube_list_marker`、`_append_sphere_list_marker`、`_container_wireframe_markers`、`_box_line_points`、`_iter_semantic_voxel_centers`。
- `active_loading.launch` 里的 `cargo_volume_mapper` 节点块。文件头写明该 launch 不再启动货图节点，ROS1 参考节点已删除。不把这个节点改写成新的适配模块。

保留：

- ROS2 节点 `scripts/cargo_volume_mapper_node.py` 及其安装项。
- `corridor_free_confidence`。它是占用计算，现有测试覆盖，不因为 ROS1 节点也调用它就删除。
- 其他 `scripts/ros1_reference/` 文件。本阶段只删货图这一条退役链。

`frontier_centroids_world` 和 `_frontier_indices_full` 先留在产品里。阶段 1 结束时重新全仓搜索。若删除可视化后产品路径不再调用 centroids，再决定 centroids 是否删除。无 query owner 时的全枚举回退，在仍有产品调用前不移入测试。

阶段 1 验收：清单中的符号在剩余产品代码和 launch 里没有引用；ROS2 节点文件与安装路径仍在；现有 ROS2 节点测试能导入该节点。不要求表面 oracle。

### 阶段 2：独立对照，再删产品标量分支

两步分开提交。

1. 把当前产品里的标量积分循环复制到测试支持模块，例如 `src/luggage_perception/test/scalar_integrate_reference.py`。这份参考自己完成 miss 和 hit 写入，不调用产品的向量化积分来制造对照结果。`test_scalar_and_vectorized_deltas_match` 改为：参考实现对产品向量化路径。同文件里现在两边都走默认向量化的对照，改为参考实现对产品路径，或改为阶段开始前冻结的完整状态和 delta 期望。不删除这个测试，也不把两个调用改成同一实现互比。
2. 产品 `integrate_points` 删除 `_vectorized` 分支，只保留向量化写入。顺序仍是先 miss、后 hit。几何锁、delta 的 `record_before`、revision 递增必须与删除前的产品向量化路径一致。标量参考仅在冻结的等价输入域要求一致；非零 yaw 的既有差异按最终验收文件单列，禁止改变生产路径来迁就标量。

miss 统一单独再提交：`integrate_depth_view` 的 miss 更新改为调用 `_batch_miss_update`。命中写入、锁语义、delta、裁剪及采样相位与固定基线的 depth_view 序列核对；不能用普通 integrate_points 标量参考替代该入口。

### 阶段 3：表面纯计算

新增一个不导入 `cargo_grid_projection` 或 `cargo_surface_projection` 的纯函数模块。输入是已分离的数组和几何标量（分辨率、内高、列索引），不接收整个可变 mapper。

- 全图入口继续走现有的 buffer reshape / 视图切片，不把全图改成“所有列的整数高级索引”。
- 增量脏列继续可以使用高级索引。
- 两个投影模块都调用这份纯函数，不再各写一遍占用顶、状态、置信度和语义多数票。
- `cargo_surface_projection` 可以继续单向使用全图初始化；全图模块不反向导入增量模块。

正确性 oracle 放在测试支持目录，或使用阶段开始前冻结的期望。全图结果与“对全部列调用子集函数”相等，只证明包装、列序和 shape，不能当作公式正确的唯一证据。

输出隔离保持现状。`v1_surface_dict`、`v2_record`、`committed_dict` 继续从快照重建列表。不删除这层复制。`v1_surface_dict` 仍读取 `mapper.geometry_descriptor` 的事实单独记录：本阶段不把它改成快照字段，也不把它写成已经复现的跨代缺陷。

复制成本用受控小规模对照，不跑整套大型评测。判门在本计划里冻结：

| 项 | 值 |
|---|---|
| 网格 | `32³`，以及非方形 `90×75×40`，分辨率都是 `0.02 m` |
| 内容 | 每种网格各一个空图、一个放置箱 |
| 重复 | 3 次预热 + 30 次计分 |
| 指标 | 当前 `surface_columns` 与新全图入口的 wall time，以及 `tracemalloc` 峰值 |
| 通过 | 新全图入口的时间 P95 和内存峰值都不超过当前实现的 1.10 倍 |
| 失败处理 | 全图入口改回视图切片上的同一公式；脏列仍用高级索引。不改用全列高级索引过门 |

同一进程、固定种子、不启动 ROS。记录命令、网格形状和两次峰值。

### 阶段 4：按剩余职责拆 store

store 继续拥有 `_txn_lock`、可变地图状态和 `apply_update` 的提交顺序。锁覆盖整次 `apply_update`：幂等、事实写入、确认、revision、snapshot 和索引发布仍在这一次加锁调用里完成。

先只抽出两类无状态代码：

- 不可变记录和值类型。
- 不读写 store 私有字段的纯投影函数。投影函数接收冻结快照，返回新的字典。

确认逻辑只有在它拥有自己的状态和明确的转换接口时才独立成模块。否则留在 store。不按 helper(store) 散布对私有字段的读写，不用 mixin 把一个类切成多个文件。

本阶段结束时列出：锁覆盖的语句、每块可变状态的拥有者、失败后哪些状态保持不变、模块之间谁可以调用谁。若拆完之后事务协调仍然超过约 800 行，在阶段说明里逐项写出剩余职责，再决定要不要继续拆。不预先规定模块个数。

公开方法在调用者核对后保持可用，至少包括：`apply_update`、`snapshot`、`v1_surface_dict`、`v2_record`、`committed_dict`、`acquire_query_snapshot`、`status_bundle`、`summary`，以及 `mapper`、`pending`、`pose_at_confirm`、`epoch`、`identity`、`map_revision`。不只核对节点上的四个投影调用。

查询索引发布失败时，已写入的事实不回滚，查询侧不可用，直到显式 reset。这个失败后的状态保持不变。

## 4. 验收

最终判定、测量程序、版本及证据规则见 [冻结验收口径](OCC_STRUCTURE_OPTIMIZE_ACCEPTANCE_20261102.md)。以下用例/命令保留为范围清单，具体冲突按冻结口径执行。

命令在新工作树根目录执行。解释器路径和依赖版本写入该阶段说明。非预期 skip 算失败。下面这组验证有限输入，不外推实机成功率。

```text
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=src/luggage_perception:src/luggage_description \
python3 -m pytest -q -p no:cacheprovider --tb=line \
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

阶段 2 开始前，用基线进程生成只读序列对照。六个冒烟用例可以包含在内：空图、一次带原点的传感器命中、一次 `mark_placed_box`、一次 `integrate_depth_view`、一次 `unmark_placed_box`、一次 `reset`。它们不是充分验收。

每一步都记录：体素状态、log-odds、`geometry_locked`、sensor shadow（值、seen、label、instance）、`source`、label、instance、revision、delta 索引、表面 JSON。store 序列还记录 epoch、revision、content digest、pending、查询是否可用。

必须另有这些序列，逐步比对，不允许只比最终表面：

- 重复 hit 直到超过 occupied 阈值，重复 miss 直到超过 free 阈值，并保留阈值两侧各一步。
- 几何锁下多次 miss，然后撤箱；撤箱后的传感器影子必须与锁定期的 miss 记录一致。
- 重复点和标签平票。
- 非方形网格、裁剪边缘、非零 yaw。
- 空输入和非有限输入。
- `reset(preserve_placed=True)` 与 `reset(preserve_placed=False)`。
- 只改元数据后，旧快照的身份和内容仍可读取。
- 修改 `v1_surface_dict` 的返回值，快照内容不变。
- 同一 operation id 相同载荷、同一 id 不同载荷、前提拒绝、迟到确认、查询发布失败、旧句柄仍可读取、显式 reset 后查询恢复。

阶段 3 另过第 3 节的 1.10 倍时间与内存门。阶段 1 过调用清单门。阶段 4 过公开方法清单和查询失败不回滚事实。

行数分开报告产品、测试和退役代码。测试侧参考实现变长是预期结果。

## 5. 请复审的点

1. 阶段 1 的删除清单是否只应包含上面列出的 ROS1 货图节点、可视化和 `active_loading.launch` 的节点块。
2. 阶段 3 的 1.10 倍、`32³` 与 `90×75×40`、30 次计分是否接受为复制成本的门。
3. 阶段 4 先抽纯投影和值类型、确认逻辑暂留 store，是否还需要在派发前写死更多模块边界。
