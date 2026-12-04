# 2026-11-02 -- OCC 结构优化独立评审

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

结论：request_changes。方向成立，但当前计划的事实依据、删除边界、状态所有权和验收覆盖不足，不批准直接派发。保留 pending_review / dispatch_ready=false。不修改产品或原计划；本记录及原线程回复构成评审意见。

审查基线为干净的 /tmp/elfin-occ-grid-acceptance-claude-g6 @ a34472d0682f35172d1fc80a0cfb654a0b8ddc16。主仓库不是产品基线。用户新增要求：移除 CargoVolume 中不用的 ROS1 代码，而非另建模块继续维护它；双后端兼容集成目标仍有效。

## Findings

1. **P1：标量分支并非没有测试调用。** test_fusion_vectorization_oracle.py:186 的 test_scalar_and_vectorized_deltas_match 遍历 (False, True)，在196行通过变量传参。独立运行该测试通过（1 passed, 7 deselected）。其他旧对照用例确有默认向量化对向量化的问题，但不能推广为整文件没有标量调用。允许删除产品标量分支，前提是把必要的独立参考实现移至测试专用夹具或将其覆盖转成冻结的完整状态/增量期望；不能删除测试或改成同一实现比较后宣称等价。

2. **P1：冻结六例缺少隐藏状态与序列边界。** grid字节和表面相等不能证明 log-odds、geometry_locked、sensor shadow、source/labels/instance、delta、revision、pending/confirmation 相同；这些会在后续 miss、撤箱和恢复时改变可见结果。至少加入命中/未命中重复到饱和及阈值两侧、几何锁下多次miss后撤箱、重复点/标签平票、非方形网格/裁剪边缘/旋转、无效与空输入、preserve_placed reset、元数据变化及旧快照保留的序列。对每一步记录完整相关状态及身份。store还需重复operation ID同/异payload、前提拒绝、迟到确认、查询发布失败、旧句柄存续、显式reset恢复和返回值修改不污染快照。六例可保留为冒烟，不能作为充分验收。

3. **P1：阶段B的独立oracle与依赖方向未闭合。** cargo_surface_projection.py目前导入cargo_grid_projection.surface_columns；让后者反向调用前者会产生循环依赖。应把共同列算术放在底层纯计算模块，由全图和增量两侧调用。独立旧实现留在test支持目录或保留足够冻结期望，不能继续以共享同一函数的全图/子集相等作为正确性oracle。该比较只验证包装、列序和shape。还要明确底层输入数组/几何参数，不传整个可变mapper作为隐式状态容器。

4. **P2：阶段B低估复制成本且重复描述既有能力。** project_column_subset当前用 [:, columns] 的整数高级索引，会产生副本；原全图路径先从buffer reshape读取。把全图改为枚举所有列可能增加全量临时数组，不能仅凭代码更短认定优化。保留全图view/切片入口、按相同公式计算，并补小规模受控时间与峰值内存对照；判门阈值、输入规模和重复次数在派发前冻结。_build_snapshot:1024已经传projection=base给surface_contract_v2；v1_surface_dict:410、v2_record:460、committed_dict:493已主要从快照组装，重新构造list是输出隔离而非可随便删除的冗余。v1仍取mapper.geometry_descriptor，需要单列检查是否应冻结；不要把尚未证明的跨代风险写成已复现缺陷。

5. **P1：阶段C不能以store只转发为目标。** _txn_lock目前覆盖整次apply_update；幂等、事实写入、确认、revision、snapshot/index发布是一个事务链。store应继续拥有锁、可变状态与执行顺序。先抽取无状态投影函数/不可变记录及独立校验；确认逻辑只有能明确拥有自身状态和转换接口时才独立。禁止helper(store)到处读写私有字段或mixin式切文件。计划必须列出锁覆盖、状态归属、失败后状态和模块依赖。公开接口不止五个：还有acquire_query_snapshot、status_bundle、summary及mapper/pending/identity等属性；需核实全部调用者，不能只检查节点四个方法签名。

6. **P2：ROS1方案应改为删除已退役链。** 本次包内检索显示to_marker_array/to_octomap_msg/publish_params的调用位于ros1_reference/cargo_volume_mapper_node.py，ROS2安装项指向scripts/cargo_volume_mapper_node.py。架构明确ROS1参考代码只能读取/迁移、不能扩展。建议在核对全仓launch、安装清单、测试和工具后，删除这一个旧参考节点及仅供它使用的mapper可视化/参数方法和专用helper，不新建ROS1适配模块。历史由Git保留。ROS2仍用的依赖/数值辅助不能按名字一并删。旧ROS1 bringup launch仍出现同名节点，需标明其不受支持或清理对应退役入口，不能留下貌似可运行的引用。也不能把这个legacy to_octomap_msg误当作独立OctoMap后端删掉。

7. **P2：frontier并非纯测试路径。** _frontier_indices在没有query owner时回退_frontier_indices_full，frontier_centroids_world又调用它；旧可视化/参数发布使用centroids。完成ROS1删除后重新核对全仓调用，才能决定将完整枚举移到测试或保留产品fallback。不要依据一条注释宣称它仅供oracle。

## Recommended scope

- A1：列出活跃入口及删除清单，移除已退役ROS1链；先做纯删除，避免把批量miss替换混在同一个验证单元。
- A2：恢复可信对照，删除产品标量选择分支，再单独合并depth miss路径；保留原hit/miss顺序、锁语义、delta和revision。
- B：收敛表面纯计算、输出隔离不变；只做有实际重复的部分，量化全图临时内存风险。
- C：先抽取无状态投影与值类型；剩余事务协调仍在store。依据剩余复杂度决定是否需要更多模块，不预先规定必须四块。
- 一个独立worktree内按阶段提交即可；另用固定基线进程生成只读对照，不必每阶段复制一棵树。任何影响产品语义或输出的修改重新评估相应验收证据，不能沿用旧SHA报告为新实现背书。
- 不跑Gazebo及整套O5–O9合理，但必须补受影响的轻量性能/资源和生命周期门。测试命令需固定PYTHONPATH或install、依赖版本、允许skip规则、夹具参数/种子、保存命令和工件hash。当前用例只有名称，尚非可复现的冻结oracle生成程序。确定性离线门要求全部预期用例零差异、零非预期skip；它验证有限输入合同，不外推实机成功率。

## Size policy

以单一职责、显式依赖和少量跨模块状态为目标，不以最小LOC为目标。300–500行可作普通模块审查提示，超过约800行逐项解释职责；这是建议阈值而非硬性验收。CargoVolume 1300行只能是第一轮清理里程碑，不足以证明结构已好。分别报告产品、测试、退役代码的行数，移动代码不算净删除；保留有价值的独立测试oracle，即使它增加测试代码量。禁止通过压缩行、删注释/类型、动态转发或大杂烩utils达成行数目标。

## Verification

静态核对基线源码、调用、安装入口及架构；独立运行一个标量/向量化delta对照用例通过。未运行全套行为验收、性能测试或仿真，未声称现有产品正确性或性能通过。

命令：PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/luggage_perception:src/luggage_description python3 -m pytest -q -p no:cacheprovider --tb=short src/luggage_perception/test/test_fusion_vectorization_oracle.py -k scalar_and_vectorized_deltas_match

## Pointers

- docs/status/evidence/occ_structure_review_20261102/scalar_delta_check.txt
- docs/plans/OCC_STRUCTURE_OPTIMIZE_20261102.md
- docs/agents/discuss/2026-11-02_1744_occ-structure-optimize-review.md
- docs/architecture/perception_architecture.md
- docs/agents/reviews/2026-11-02_1626_occ-dual-backend-integration-intent.md
- a34472d0682f35172d1fc80a0cfb654a0b8ddc16
