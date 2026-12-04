# 所有权对照、成本拆解与 Surface 分步计划

- status: proposed
- owner: 执行时绑定具体 agent/model；本文件不派发
- baseline_revision: c5e9d5b968f84490a49877581a1e682c867aa26f
- candidate_revision: f6fca3e5bccf4abf8678dc1fc605cbfa2480b8ae
- source: docs/agents/eng/2026-10-28_0100_occ-keyset-cause-review.md

## 目标与范围

按顺序做三件事：同一查询配置下比较两个已冻结提交的 Off 延迟；在新修订里用 `OccupancyDiagnostic` 拆开剩余成本并单独验证诊断开销；最后单独改 Surface 扫描。不打开 discretize，不改概率、域判定语义和验收门限，不启动 Gazebo，不重跑已经通过的 `observer_keyset_checks` 接口用例，不把单窗口结果升级成产品验收。

产品目录外的现有脏文件不动。旧证据和旧 harness 只读。新证据根目录：

`docs/status/evidence/occ_owner_b1/occ_keyset_ab_surface_20261028/run01/`

三步的成功条件彼此独立。对照测完但门限仍失败，诊断任务仍可继续。诊断或 Surface 的新语义故障只标记该步，不改写 `c5e9d5b` 与 `f6fca3e5` 已有的正确性结论。

## 共用协议

输入是原 lossless 四组：1 cm，0/20 箱 × 30k/100k，offset 0.5，cross 0。几何 `geometry_chamfer.yaml`，配置 `config_chamfer_r0p01.yaml`。默认 discretize=false。Release，OctoMap 1.9.8，同一台机器。逐文件记录夹具、几何、配置、harness 和两个二进制的 SHA-256。

每个计分窗口 3 次预热加 30 次计分。窗口内逐帧 AB/BA 交替，两侧各持独立累计 store，每个窗口新 worker。P95 是 30 个样本升序后的第 29 个，零基下标 28。描述性中位是第 15 与第 16 个的平均，报告里写明，不与 P95 混用。样本少于 30、缺指标为 `not_evaluated`。NaN/Inf 为 fail。与门限相等通过。一个窗口失败则该门限失败，不用合并后的 90 个样本掩盖。

查询顺序两侧相同：integrate，然后 acquire 与 ROI，然后同一快照连续两次 surface，最后概率树摘要。integrate 外部计时不含 acquire、ROI、surface 和摘要。摘要不等立即保存该帧输入、两侧树和两侧 SHA，并停止该分支。

超时：就绪 60 s，帧 180 s，surface 60 s，退出 30 s；超时后 terminate，5 s 后 kill 并 wait。部分启动也要清理。不删除未完成窗口。串行持有 `/tmp/elfin-occ-backend-perf.lock`。测量预算 8 小时，不含等锁；超时未跑的窗口记 `not_evaluated`。

原门限只作报告，不在本计划内放宽：30k integrate P95 ≤ 500 ms 且 max ≤ 1000 ms；100k P95 ≤ 2000 ms 且 max ≤ 5000 ms；acquire、ROI、surface 首次查询 P95 ≤ 100 ms 且 max ≤ 250 ms。

## S0：实验入口

不修改 `src/uld_occ_observer/`。从 follow-up harness 复制到新证据目录后再改，原目录保持不动。

两个二进制从上述两个提交干净检出，各编 Release，再链接同一份 worker 源码。worker 只调用 `integrate()`，不调用 `collect()`。记录两个产品 SHA、两个二进制哈希、harness 哈希、几何、配置、manifest、`surface=true`、摘要开、预热 3、计分 30。身份字段不再把两侧都写成 `c5e9d5b`。

复制后的 driver 测试保留原判定：缺摘要、29 个样本、NaN、单窗口失败被合并统计掩盖，均不得通过。不把这些测试当作产品接口回归。

预演用 128 点、3 帧、两侧 worker、`surface=true` 和摘要。摘要一致才进入 S1。预演上限 30 分钟，零计分帧，失败不消耗测量预算。

## S1：Off 对照

四组各 3 个窗口，共 12 个。每窗是 `c5e9d5b` Off 对 `f6fca3e5` Off。这是本步唯一的产品时间对照。

每窗报告两侧 integrate、acquire、ROI、两次 surface 的中位、P95 和 max，以及 33 帧输入 SHA 与概率树 SHA 的比对计数。`f6fca3e5` 相对 `c5e9d5b` 的 integrate 差值按帧配对后再取中位，不用两个 P95 相减。

本步完成的含义是 12 窗都有 30 个计分样本，且 33 帧语义全等。门限失败照实记录。一次窗口通过不把 100k 或 surface 写成产品验收。`surface=false` 的上一轮时间差不进入本步结论。

## S2：诊断类与成本拆解

S1 报告落盘之后才改产品。新提交的父修订是 `f6fca3e5`。只增加诊断，不改射线集合、概率、discretize 默认值和 `Snapshot::surface()` 的扫描循环。

新增 `OccupancyDiagnostic`，接口按已确认的分类实现：

- `span()` 记录九个互斥阶段；Off 不读时钟。
- `detail()` 记录射线生成、过滤去重、树更新、块维护；只有 Detailed 读时钟。
- 计次接口替换 `OccupancyScan` 和 `UpdateProfile` 上重复的访问计数。Off 不增加这些计数。`OccupancyScan` 只保留 free、occupied 和功能性射线计数。
- `domain_check()`、`free_insert()`、`occupied_insert()`、`hit_erase()`、`release_free()`、`release_occupied()` 只在 Detailed 读时钟。
- `record_surface()` 只接收 `surface()` 已经算好的样本，不改变扫描循环。
- `finish()` 用九个互斥阶段计算 residual。
- `ObservationStore::diagnostics()` 和 `WorkerDiagnostics` 保持累计状态，不并入这个类。
- 回执上的四个验收时间字段保留，Off 仍然填写。

调用点：

- `integrate()` 持有会话，并用 `span()` 包住现有互斥阶段。
- `castFreeRay()` 用 `domain_check()` 包住 `domain.active()`，用 `free_insert()` 包住 `free_cells.insert()`，再用计次接口记录命中或未命中。
- occupied 的域判定和插入使用对应的两个计时器。
- hit 从 free 删除的循环使用 `hit_erase()`。
- `apply()` 和 finalization 不再读取扫描之后，用两个 release 计时器包住 `free_cells.clear()` 与 `occupied_cells.clear()`。清理只改变释放时刻，树的更新顺序不变。

新增行为测试，不重复复用扫描和非法端点用例：Off 的拆分耗时和诊断计数为 0；Detailed 与 Off 的 free/hit 集合和树字节相同；release 计时发生在 `apply()` 之后。`observer_keyset_checks` 仍须通过，因为它包含旧用例，但本步不把它算成新覆盖。

测量使用新 SHA，查询配置与 S1 相同。

1. 语义：四组各 1 窗，`f6fca3e5` Off 对新 SHA Off。33 帧概率树 SHA 全等才继续。不等则诊断构建无效，不解释其耗时。
2. 开销：四组各 1 窗，新 SHA 的 Off 对 Detailed。integrate 的 P95 比 ≤ 1.10 且 max 比 ≤ 1.20 的窗口，拆分时间可以用来说明 Off 的构成。未过线的窗口只保留机制观察，内部时间不写成 Off 占比。
3. 报告每窗 Detailed 的域判定、free 插入、occupied 插入、hit 删除、free 清理、occupied 清理的中位。这些时间嵌在父阶段内，不与父阶段相加，不用两个 P95 相减。清理时间与 Off 的尾部并排列出，尾部在未单独计时前不命名为清理。

## S3：Surface

S2 报告落盘之后才改扫描。单独提交，只改 `snapshot.cpp` 的 `Snapshot::surface()` 及其直接测试。不改 `occupancy_grid.cpp`，不改射线和诊断计时。

改代码前先写设计说明，并满足这些不变量：列的 `active_count`、`known_count`、`has_occupied`、`top_z` 与全图扫描一致；占据被删除时顶面高度仍正确；同一快照第二次查询命中缓存且 `scanned_cells=0`；快照修订变化后不沿用旧列。设计未写明删除占据时如何更新顶面，不得开始改循环。

验收测量仍用 S1 的查询配置。四组各 1 窗，Surface 提交的 Off 对 `f6fca3e5` Off。逐帧概率树 SHA 相同，并在计时外比较两次 surface 的列摘要。列摘要不等则该优化失败。延迟只报告新侧首次 surface 的 P95 和 max，对照 100/250。一窗结果记为单窗口证据，不写成 Surface 产品验收，也不启动三重复战役。

## 报告

每步结束后写 `REPLAY.md` 和该步报告。S1 写 `AB_REPORT.md`，S2 写 `SPLIT_REPORT.md`，S3 写 `SURFACE_DESIGN.md` 与 `SURFACE_REPORT.md`。报告分开列出语义、单窗口门限和产品验收。产品验收在本计划结束时仍为未完成。正式 O5/O6/O7 不在本计划内。
