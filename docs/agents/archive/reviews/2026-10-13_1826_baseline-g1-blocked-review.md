# 2026-10-13 -- BASELINE G1 blocked evidence review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

接受 BASELINE 保持 blocked、没有启动计分两箱的处置，但不能接受 B0-B3 全通过及
首个未满足门只有 B4 的表述。代码 e5d792b 是使能提交，不是通过提交；第二项仍不派发。
本次只读审查源码、测试和产物，没有仿真、没有改规划行为、没有重新运行测试。

## Findings

1. B3 未满足。test_baseline_gates.py 的 TestOccupancyObstacle 只验证
   occupancy_collision_boxes 插入后非空、移除后为空；没有相同 q/载荷下生产检查的
   COLLISION/valid 对照，没有接触对。不能替代计划 B3 的安全负例。
2. B2 部分覆盖。test_baseline_zero_voxel.py 验证合法写入和出界失败、不前进 revision；
   这不能单独证明 add 响应传播、pending 零次下一箱规划及确认后同快照消费。需要索引
   其它测试的具体用例与断言才能签全门；未放箱的 live 运行不提供地图交接证据。
3. B6 未满足。失败 replay/manifest.json 明确 capture_complete=false、
   replay_possible=false、missing=[last_boundary]。在补齐失败边界捕获前，不批准盲重跑。
4. 执行配置须澄清。runner 没有 corridor_planner 参数；该提交 sim_world 和 selector
   默认均为 graph，因此按 runner 与默认值推定本轮为 graph，不是此前的 lattice 实验。
   manifest 未保存解析后的该参数，需保存 runtime 参数确认；不要未经授权切换算法来复现。
5. launch.log 中有 43 条 planning candidate（43 个不同编号），首个 808 剩余 59.88s，
   最后 760 剩余 3.04s；43 条 sampler miss 重规划日志。不能把 828 几何可行槽说成
   828 条路线全部失败，日志计数也不代替逐候选结构化归因。
6. 演练 manifest 是 b1de4cb + dirty_lines=15，而 e5d792b 是随后提交。
   不可称为 e5d792b clean 计分运行；需用文件清单/哈希证明演练代码与提交对应。
7. evidence 路径在主工作区不存在，实际在 /tmp/elfin-master-pack-baseline-g1 下。
   当前入口必须给出 worktree 绝对位置，或原样归档到主工作区 evidence 后验证哈希。

## Recommended Next Boundary

先补记录，不扩大实验：更正 B2/B3/B6 状态，定位原始 Select 输入和参数及第一条失败边，
建立演练文件到提交的映射并归档证据。若只能找到摘要，则明确 not_replayable，先补捕获。
这不是重新授权 live run，也不是向 SEED-CHAIN 派发。任何超出原 G1 停止边界的
规划诊断/算法切换，需另定同 lineage 的后续范围。

## Pointers

- `docs/plans/master_pack_baseline_seed_chain_recovery.md` (ecab808, B2/B3/B6)
- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/agents/eng/2026-10-13_1756_master-pack-baseline-g1-blocked.md`
- `/tmp/elfin-master-pack-baseline-g1/docs/status/evidence/master_pack_recovery/2026-10-13_g1/rehearsal/manifest.json`
- `/tmp/elfin-master-pack-baseline-g1/docs/status/evidence/master_pack_recovery/2026-10-13_g1/rehearsal/dumps/box_00_PLANNING_BUDGET_EXHAUSTED/replay/manifest.json`
- `/tmp/elfin-master-pack-baseline-g1/src/luggage_planning/test/test_baseline_gates.py`
- `e5d792b86384f5ab16f2a4348968f964f4a567ff`
