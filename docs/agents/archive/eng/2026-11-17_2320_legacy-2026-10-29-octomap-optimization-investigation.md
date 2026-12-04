# 2026-10-29 -- OctoMap 优化方向调研与源码核查

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

调查对象为干净 worktree `/tmp/elfin-occ-octomap-perf-cursor-g1` 的 d49b49bfbae247d6e69246c2b7d6e79eb39be0a0。仅阅读源码、已有证据和原始技术文献；未修改产品、未运行新基准、未建立新 worktree、未新增验收门或派发任务。

优先方向是：分离树写入与快照维护成本；试验 OctoMap 官方 lazy_eval 批更新；如果块维护显著，优化块内存布局；再考察空间顺序和冗余搜索。保留全部射线、端点、1 cm、每帧每格一次概率更新。收益尚未实测，不承诺加速倍数。

## 环境与直接证据

- Release 构建 flags 指向 `/opt/ros/humble/include`，ldd 指向 `/opt/ros/humble/lib/x86_64-linux-gnu/liboctomap.so.1.9`；ros-humble-octomap 包为 1.9.8-1jammy.20260226.005011。系统 `/usr/include` 另有 1.9.7，不作为该产品的唯一源码依据；关键机制已在实际 1.9.8 头文件复核。
- 已归档 1 cm、0箱、30k、rep0：计分 index3/4 的 preparation 77.7/78.1 ms，fusion 677.3/696.0 ms，changed_keys约107万；index31/32 的 preparation 80.4/80.7 ms，fusion 210.0/203.5 ms，changed_keys约7万。
- 这些是 receipt 阶段计时。receipt.fusion_ms 从 preparation 结束计到 finalization 之后，包含 finalization；ProfileStage::Fusion 的词法范围不包含 finalization。后续归因必须统一边界，不能直接混减。
- 概率饱和、树展开/剪枝、块复制都可能影响早晚帧差异。已有相关性不能确定各自贡献。

## 源码确认的成本

### 1. 一个 key 可能进行三次从根开始的查找/更新路径

`OccupancyGrid::apply` 先 `tree_->search(key)` 读取旧概率，再 `updateNode(key, hit, false)`。OctoMap 1.9.8 的 updateNode 内部再 search，判断是否已在同方向夹紧阈值；若需要更新，再由 updateNodeRecurs 从根向叶递归。因此已有、未饱和 key 通常有三次路径访问；缺失 key 的搜索可能提前结束，不能按三条完整路径计数。已同方向饱和 key 仍有外部与内部两次 search。

### 2. 每次更新都进行祖先维护和剪枝尝试

lazy_eval=false 时，每层递归返回都尝试 pruneNode，否则 updateOccupancyChildren。已剪枝节点再次被细分更新时可能 expandNode。剪枝要求八个叶孩子的概率等价，不只是 occupied 分类相同。结构变化是源码确定的机制，但尚未测其在本负载的占比。

### 3. 快照块内部仍是红黑树

`CellBlock = std::map<CellIndex, CellValue>`，外层 BlockRegistry 和本帧 modified 也为 std::map。每个 mutation 查 modified；第一次触及旧块时复制整块 map；再写入块内 map。每块只复制一次，但复制一块意味着复制其多个节点，而非一次连续内存复制。

### 4. mutation 缓冲有增长和销毁成本

apply 内新建 vector，逐变化格 push_back，无 reserve。可以产生扩容搬运，但不能把全部 fusion residual 当作分配耗时。返回 vector 与此前 TR1 KeySet 返回复制不是同一个问题，不应未经证据宣称存在同样复制。

## 优化候选排序

| 方向 | 预期机制与优先级 | 代价/适用边界 |
|---|---|---|
| 官方 lazy_eval 批更新 | 首个树侧试验：所有 unique free/hit 用 true，帧末一次 updateInnerOccupancy | 减少逐key祖先回传，但末尾遍历现有树；不会自动执行 prune；可能增加节点/RSS，也可能对稀疏更新不利 |
| 连续存储的8³块 | 若块维护占比显著，优先于换后端：512槽数组+known位图，保持块级不可变快照 | 消除块内逐节点分配与查找；稀疏块内存可能增加；需修改ROI/Surface/restore访问，不应与lazy同次混改 |
| 空间顺序更新 | free/hit分别按Morton顺序或块顺序处理，保持集合和hit优先 | 可能改善缓存、剪枝/展开局部性；排序/编码必须计入总耗时，不能保证净收益 |
| 同方向饱和快速返回 | 利用已有before结果，按树自身clamp阈值跳过不会变化的updateNode | 可省饱和格第二次search；主要利于后期，不能解释为解决前几帧的大量变化；相反方向必须更新，不维护跨帧跳过名单 |
| mutation容量管理 | 有界reserve或缓冲复用，测分配与销毁 | unique总数是容量上界但可能过度分配；当前约百万变化格时24字节/项约24MB，仅有效数据，不等于RSS |
| 合并旧值读取与递归写入 | 单次树遍历返回old/new状态 | 收益假设合理，但公共API不直接提供；涉及库封装/派生或fork，维护成本高，排在官方API和布局优化后 |
| 并行写树、GPU、替换后端 | 长期候选 | 当前共享树祖先/分配/剪枝会发生写冲突；不能简单omp并行apply。官方射线接口的写树也使用critical |

### lazy_eval 的特别注意事项

官方接口保证插入后需要 updateInnerOccupancy。实际实现是遍历存在的子树更新内部概率，不执行剪枝。若另加 prune，它的耗时必须纳入同一帧，并与不剪枝版本分别测量；不可悄悄延迟到计时外。旧快照不变，新的查询/序列化只能在批更新完成后发布。叶节点概率等价并不保证树形状或序列化SHA相同；结构改变的实验应逐最低层key比较概率、unknown/free/occupied和查询结果，不能将结构字节差异直接判作地图语义变化。实验出错也不能发布内部概率未完成的树；现有collect失败不apply与apply中途失败不是同一种保证。

### 不应采用的捷径

- 不以classified occupied/free未变为理由跳过未饱和概率更新。
- 不用OctoMap原生changed_keys替换当前概率mutation：其代码记录新增/占据分类变化，不能覆盖所有log-odds变化。
- 不直接对search返回的节点指针setLogOdds以省遍历：可能命中被压缩的粗叶，且绕过祖先维护。
- 不将insertPointCloudRays作为当前批更新替代，它逐射线写入，不能假设保留当前每帧每格一次的规则。
- 不开启discretize、减少射线或增大网格来冒充同语义优化。

## 外部研究

1. OctoMap官方lazy_eval/updateInnerOccupancy是现成API，应优先于另起后端。内部遍历、自动剪枝和饱和提前返回可直接由当前版本源码证明。
2. OctoCache（ASPLOS 2025）针对昂贵内存访问，研究缓存、Morton顺序和流水并行，与当前树遍历问题相关。缓存延后回写会引入新的状态所有权；其查询须读取缓存中的最新值，不能只读底层树。论文结果不是本ULD负载的预期收益。论文给出了公开源码链接，但本次浏览未成功读取该分支，未审计实现/API兼容性。
3. UFOMap属于后端替代；OctoMap-RT属于GPU/CPU混合方案。两者均不能自动优化我们自建的CellBlock。当前不建议因此改规划器或迁移生产。

## 建议的最小后续调查

这不是新增产品验收协议或已派发实现计划。先用既有四组1cm输入完整回放原33帧，保留前三帧地图历史；重点比较index3/4与31/32，不只抽慢帧从空图运行。一个粗粒度计时包住整个apply，一个包住块维护；末尾树传播/剪枝单列，避开逐key读时钟。若使用采样profiler，另列其受扰运行结果。

先确认树侧/块侧谁值得动，再一次只改一个候选。功能比较使用相同key概率和查询结果，涵盖饱和后反向观测、剪枝区域重新展开、恢复后继续更新与老快照。性能对照沿用已有Off、相同surface/query配置及完整阶段成本，报告绝对耗时、内存和逐帧差异，不另加百分比上线门。正式性能重测仍需后续具体执行计划，不能用本次研究替代产品验收。

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_bitmap_functional_20261028/run01/ldd.txt`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/observer.cpp`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/include/uld_occ_observer/snapshot.hpp`
- `/opt/ros/humble/include/octomap/OccupancyOcTreeBase.hxx`
- https://octomap.github.io/octomap/doc/classoctomap_1_1AbstractOccupancyOcTree.html
- https://octomap.github.io/octomap/doc/OccupancyOcTreeBase_8hxx_source.html
- https://doi.org/10.1145/3676641.3716263
- https://minlanyu.seas.harvard.edu/writeup/asplos25.pdf
- https://github.com/KaiserV2/OctoCache/tree/cache3.0
- https://arxiv.org/abs/2003.04749
- https://graphics.ewha.ac.kr/projects/details/octomap-rt/

## Historical provenance

Imported from `docs/agents/eng/2026-10-29_octomap-optimization-investigation.md`; original SHA-256 `29f8cff918e6d5eed9010d123b44060b2e5bd66fb2c5d1ea4f62ab252750a75c`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
