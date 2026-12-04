# KeySet 后续修正与补测计划

- status: proposed
- owner: eng/codex，性能执行拟沿用 cursor/grok-4.6；正式派发时绑定具体 owner
- product_revision: c5e9d5b968f84490a49877581a1e682c867aa26f
- baseline_revision: 91cd5f082d824f3c6c43eece1a23a3223523ba22
- source: docs/status/evidence/occ_owner_b1/occ_keyset_closeout_20261027/CLOSEOUT_REPORT.md

## 目标与范围

修复测量工具的故障判定，补齐候选版本阶段归因、内存和 Surface 证据；本计划不优化产品算法、不启动正式 O5/O6/O7、不打开 discretize、不改门限、不启动 Gazebo。既有正确性通过、诊断性能失败、产品未通过结论保留。

冻结产品 c5e9d5b；普通测量仅更改独立 harness。确需采集 mutation 容量时使用独立诊断构建，其源码补丁、二进制哈希与冻结产品分列，不能将其时间作为产品 Off 成绩。产品目录之外的现有脏文件不动。

新证据根目录 `docs/status/evidence/occ_owner_b1/occ_keyset_followup_20261027/run01/`。不修改旧证据及旧 harness；复制后维护新 harness，保存来源与 diff。此文是待执行方案；未绑定 harness/计划提交和最终命令前不得作为 dispatch_ready 任务。

## S0：冻结输入和修复 harness

输入包括四组原 lossless manifest（1cm、0/20箱 × 30k/100k、offset=.5/cross=0）、配置、几何、冻结产品和测量源码。逐文件 SHA256，包含全部帧和 manifest；保存编译器、Release flags、CPU/affinity、OS、OctoMap 1.9.8 包版本与实际加载路径。默认 discretize=false，配置哈希与默认 YAML 哈希分别记录。

修改新 harness 的 campaign.py、gate.py、test_gate.py、profile_worker.cpp：

1. correctness 从实际校验归约；任意存在的 digest 不等即 fail；digest 缺失、未执行或校验不足不得通过。有限覆盖通过须同时带 expected/checked counts。保留既有回归结论，区分本次 campaign 的语义校验。
2. 用 worker 身份记录 baseline/candidate 或 off/stages/detailed；AB/BA 执行顺序独立字段。mismatch 保存帧号、输入、两侧树、两侧明确标签的 digest、运行身份。
3. 所有复用要求产品、harness、二进制、配置、几何、manifest、模式、采样策略哈希一致。拒绝旧目录覆盖；失败尝试归档而非删除。
4. 缺指标、缺样本、NaN/Inf 拒绝通过。已观察到的门限失败记 fail，未完成覆盖单独记 not_evaluated；不能用一个总状态抹掉二者。
5. worker 的模式、是否查询 Surface、是否导出 digest 参数化。概率摘要在计时外；每帧保存摘要，不仅比较响应。完整摘要检查仍会改变帧间缓存/内存状态，应在报告写明，跨 campaign 不据此强行解释时间差。
6. 启动60s、帧180s、Surface60s、退出30s超时；双 worker 部分启动失败也必须 finally 清理。退出失败 terminate，5s后 kill 并 wait。保存输出与异常。
7. 启动失败属于预演/基础设施失败，不补造计分样本。测量阶段超时计故障，保留未完成窗口。不可删掉超时后只汇总幸存的快速帧。

行为测试全部通过：AB/BA 各一次 mismatch 标签正确；缺失 digest 不通过；零窗口不通过；29样本不通过；30个样本P95取第29个；阈值相等通过；Surface仅max失败；合并统计隐藏单窗口失败仍判失败；配置/manifest变化拒绝复用；启动、读帧、退出超时及第二worker启动失败都无残留进程且保留证据。用小型 stub worker，测试超时采用短测试值，正式值不变。每项一次确定性触发，不宣称故障成功率提升。

## S1：预演与冻结

同一机器、Release、OctoMap 1.9.8；候选源码 c5e9d5b 干净。在独立构建目录重建 worker，保存 ldd/构建日志。无需重跑未受影响的全部产品正确性战役。

先运行全部 harness 测试，再用128点微型输入跑两个worker各3帧，确认模式、样本排除、非空digest、超时、目录保护和关停。预演最多30分钟，失败不进入测量矩阵；修复后再次预演。将最终 harness、计划和 replay 命令提交/冻结，记录精确 SHA。

统一 driver 应提供 mode-overhead、surface、memory 三个显式 suite；实际参数和完整 shell 命令写入 `REPLAY.md` 后才派发。这里描述执行过程，不虚构当前脚本已有这些入口。串行取得 `/tmp/elfin-occ-backend-perf.lock`，等待期间不启动重负载。总测量8小时（不含等锁），窗口启动前检查剩余预算；硬截止后按超时清理规则结束，未完成项列 not_evaluated。

## S2：冻结候选阶段归因

四组输入均测。每个对照分别为 c5e9d5b Off/Stages、Off/Detailed；同一帧 AB/BA 交替，独立累计 store，每rep全新worker。每窗口3预热+30计分，每组每种对照3rep，共24 paired windows。每对照两侧执行相同查询/摘要流程，逐帧完整概率摘要相同；否则立即保存失败案例，停止该语义不一致分支。

保留原工作序列：integrate→acquire/ROI→同快照两次surface→概率摘要。所有阶段时间不含摘要。采集 integrate 外部时间、所有已有顶层/嵌套span、生成/活跃/重复keys、unique free/hit、changed、known、block复制计数。

每窗口报告P50/P95/max和帧内 stage/integrate 比例分布；嵌套不能与父阶段相加，不能用两个P95相减解释成本。四组均独立结论。Stages/Off每窗口P95比<=1.10且max比<=1.20才用于低扰动定量归因。Detailed也用同样界限标注可比性，未过时只作受扰动机制观察，不将内部占比当成Off精确比例。正确性不依赖开销门。

分析必须回答：KeySet后实际最大的顶层阶段是哪一个；Fusion内tree/block和未归属部分各是多少；是否随changed_keys/复制格数变化。mutation成本尚未单独测出时，不把剩余时间直接命名为分配耗时。

## S3：Surface补测

四组负载，每组下列三类各30样本，不合并类别；Off与Stages配对、AB/BA交替。

- cold-first：30个全新store/worker，每个只融入对应fixture一帧，然后第一次查询surface；初始化、融合不计入surface时间。它测的是新地图首次构建，不能称为空地图或操作系统冷缓存。
- post-update：3预热+30帧累计地图；每个计分帧确认map_revision变化，对新snapshot第一次查询。若changed=0不得凑数为重建，列实际覆盖不足；不调整输入来凑通过。
- cache-hit：上述post-update同snapshot立即第二次查询，与第一次结果内容摘要相同，内容摘要在计时区间外。

Stages证据：前两类 cache_hit=false、scanned_cells等于当前实现全图shape乘积；cache-hit=true且scanned_cells=0。记录lock_wait、total/build、输出列数和完整surface结果摘要。Off不伪造profile字段；Off用于延迟判定，Stages用于机制确认。不能从第二次调用极快单独宣称内部命中已经被观测。

每类每组Off样本>=30；P95<=100ms、max<=250ms。Surface profiling开销也报告；亚微秒cache路径不以不稳定比值否定功能，提供绝对差及计时分辨率，不用其Stages时间替代Off成绩。

## S4：内存补测

分两种测量，不能混称产品峰值：

A. 冻结Off产品：四组各3个新worker窗口，每窗3预热+30帧；保留正常查询但关闭checkpoint digest分配。相同序列在独立语义回放中验证。每帧记录当前RSS（Linux /proc）、进程ru_maxrss及tree估算、known/changed/block计数。给出每窗口高水位与四组范围，不把ru_maxrss当成本帧分配。退出后记录峰值。旧377432KiB包含摘要路径，不能直接归因于mutation。

B. 仅诊断构建：四组各一窗3预热+30帧；在apply返回前记录mutation size、capacity、sizeof、size*sizeof、capacity*sizeof、容量增长次数及旧新容量，说明最后两项分别是有效载荷和vector已获存储，不含allocator元数据、整个进程或其他容器。容量增长时搬移的时间若未直接采样，不估算成已测时间。增量统计不在每格读取时钟；若需分析allocation CPU，另用采样profiler并标记扰动。

诊断构建基于c5e9d5b的独立补丁，计时不能进入Off门限。其逐帧概率、receipt关键计数与冻结版本相同，否则该诊断构建无效。内存暂不新设未经需求定义的上限；本轮完成条件是四组覆盖、统计单位清楚、对象容量和进程峰值区分、原始数据完整。

## S5：汇总、判定与后续优化入口

输出 `HARNESS_TESTS.md`、`IDENTITY.json`、`REPLAY.md`、原始JSONL/YAML、`STAGE_REPORT.md`、`SURFACE_REPORT.md`、`MEMORY_REPORT.md`、`FINAL_REPORT.md`。逐组逐rep列 expected/actual samples、语义结果、计时门限、机制覆盖与未测原因。

原门限：30k integrate P95<=500ms/max<=1000ms；100k<=2000/5000；acquire/ROI/surface<=100/250。每窗nearest-rank，n30时index28。要求所有指定窗口过门是有限样本的AND回归规则，不推断长期95%可靠性；这次任务以补齐诊断为交付要求，产品性能失败不等于诊断任务失败。已知故障不反复重跑直到偶然通过。

正确性回归、诊断性能、产品验收三条继续分列；新语义故障必须明确标记影响范围，不自动推翻不相关历史证据，也不能沿用旧pass覆盖新故障。正式O5/O6/O7仍未完成；本任务不解锁后端比较。

仅在补测后提出新优化任务：Fusion占主导时按tree/block/分配实测再拆；Surface全图扫描超标可单列缓存/增量维护设计。方案需保持概率/域/快照身份不变量，单独冻结验收。不得预设mutation就是主因，不得默认打开discretize补门。
