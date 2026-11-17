# 2026-11-06 -- G2 判官与合并器完整入口审查

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

审查基线：286414a0e09fad4156fa1ad5a4187a08f24331a5。本轮完整阅读 merge_verdict.py、a0_verify.py、ledger.py，检查 judge.py 的正式入口、逐 case 重算、A0/A1/A5 与 selftest 接线，并核对实际两份 VERDICT_v2/REUSE_MAP。范围是验收工具链，不是重新审查 G/O/C1 产品全部源码。此前逐补丁复核范围过窄；本文件将当前已知问题统一收口，替代按单点继续追加的修复安排。

结论：当前存在多条可复现假通过路径，不能仅修 A5 两个分支便宣布工具链闭合。最严重反例通过完整 merge_verdict CLI：用真实源 verdict 配合另一套只有 PASS 终态的账本，既没有请求也没有消费路径，仍 exit 0、A0–A5 PASS。下列缺陷是已有冻结要求未被判官兑现，不增加性能、实机或产品行为门。

实际归档的 A5 四项明细齐全；run02 三个局部失败被 run03 替代，ledger/regression/replay 的当前输出均 PASS。本审查不将合成反例说成真实产品失败，也不声称真实数据已经损坏。修复后能否完全离线闭合，取决于原始载荷是否足以支持更严格重算；不能先承诺一定不用补采。

## Findings

### F01 — A5 结构完整性和语义一致性未校验（高）

merge_verdict.py:122–180 只要求非空 dict；不要求四个子检查齐全，不校验 issue scope/rule，PASS 直接跳过，局部非 PASS 的 issues=[] 无阻断。实测五种输入均 PASS：删 regression、非 PASS 清 issues、带失败 issues 改 PASS、将局部 issue 改 global/regression、headline 改全局 FAIL 但 detail 不变。

修复：定义四项必需集和状态枚举；逐层类型检查；非 PASS 局部项必须有完整非空问题集；scope/rule 必须允许豁免且 group/case 属于冻结矩阵；PASS 与 issues、headline 与 detail 必须一致。未知结构/状态、缺项一律具名不通过，不能仅依据字段名字决定局部性。

### F02 — 来源 verdict 与实际读取账本没有内容绑定（高）

_run_of 仅从 archive 字符串正则截取 g2/runNN；/unrelated/g2/run02_stale/not-the-archive 仍满足绑定。_per_id_state 从 REUSE_MAP 所在根另找账本，优先采用隐式 *_judge_input 目录；不验证它是源判官实际审过的对象，也不校验源 verdict 对应的账本摘要。源 verdict 的 A0/A1/A5 字符串可被嫁接到其他账本。完整 CLI 反例已证全部 PASS。另实测原账本 FAIL、影子目录 PASS，读取结果为 PASS。

修复：显式记录并校验规范 run_id、归档相对路径、每份账本 SHA256、freeze SHA256、源判官版本与报告摘要；相对路径须在声明归档内，拒绝模糊前缀、隐式影子目录和重复绑定。每个来源必须实际绑定被读取字节。重算/摘要验证二者至少覆盖所有输入依赖，不能只哈希最终 JSON。合并计划还须验证两来源的产品与接口/输入政策兼容、工具变更允许复用的范围，当前 collection_deps/dependency_diff/reuse_verified 只是未消费的说明字段。后者是静态缺口，不表示本次两产品实际不同。

### F03 — 逐 ID 汇总丢失子步骤，FAIL 优先级错误（高/中）

_per_id_state 和 _scope_gate 以某 ID 任意 PASS 作为命中，只要没有字面 FAIL，其他子步骤 NE/BLOCKED/未知仍可被掩盖。实测 R03 一个 PASS + 一个 NOT_EVALUATED 返回 PASS。实际 R03 有七个终态子步骤，当前只要求 R03 这个 ID；缺失 old-handle 等步骤不能独立阻断。_scope 另先检查地图自报 PASS 与账本差异，再处理账本 FAIL，实测真 FAIL 被降为 NOT_EVALUATED。A0/A1 的 min 排序也不是明确严重度排序，FAIL 和 NE 共存可能优先显示 NE。

修复：冻结 case→必需 subprobe 集，按 run/backend/hull/consumer/case/subprobe/request 关联，要求各必需子步骤恰好一个合法终态；可选诊断步骤显式列出。FAIL 优先，不让 map 自报覆盖原始事实；未知和缺失不得被其他 PASS 抹去。采用统一状态枚举与明确聚合表，别排序任意字符串。

### F04 — A0 运行身份覆盖和输入/配置闭包不完整（高）

a0_verify._probe_entries 默默跳过不存在文件；verify 只核对已提供 probes，零 probe 也 PASS。用仓库自带 mini freeze 实测正常、空列表、缺失 probe 文件均 PASS。部分 probe 删除同样没有预期全集比对。当前 verify 遍历 source/install/T1 scripts，但不遍历运行输入/TF/场景配置内容；实际 FREEZE_G2C.manifest 里的 prep_inputs_json/sfree_dir/scene_tf/o_config 等只是路径。inventory 有输入 hash 记录，但正式 A0 路径未将这些记录和实际字节闭合。

修复：冻结必需进程/角色/实例及被测入口覆盖集，每个运行实例有身份探针并关联 run、PID/starttime、采集阶段；缺文件/空集/缺角色/缺实例必须阻断。将实际使用的输入、TF、外置配置及对应期望摘要纳入可离线重算的闭包，关联事件所引用输入。允许分片/去重，不以总 probe 数替代覆盖。先核验已有 inventory/载荷能否证明当时字节；今日补哈希不能倒推历史。

### F05 — A0 核验结果未绑定当前 freeze/归档（高）

judge._freeze_gate 在结构通过后，仅凭 a0_verify['verdict']=='PASS' 放行；不验证核验结果所指 freeze、probe 文件、run 或 digest。实测将 {'verdict':'PASS','freeze':'/another/FREEZE.json'} 传给正常 freeze，A0=PASS。因此即使 a0_verify 本身修好，调用接线仍可拿错报告。

修复：正式判官直接调用独立核验器，或校验其带有完整输入内容摘要的结果；当前 run/freeze/probe 闭包必须一一匹配。验证缺摘要、错 freeze、错 run、漏 probes 的报告均拒绝。合法离线重判无需让采集提交等于判官提交。

### F06 — A1 未要求完整接线负例，selftest 与正式输入校验不等价（高）

_a1_gate 验证十二 mutation ID，但 gate_wiring 只要求非空及 w09 健康控制 PASS，没有接线负例必需全集。实测删除全部负例，仅留 w09，A1=PASS。selftest 用 judge_events(...,known_ids=...)，judge_archive:885 则不传 known_ids；未知 observation 在自测拒绝，在正式默认路径无问题，已复现。mutations 对任意 problems 都算拒绝，没有核对 expected_rule。版本戳只读 git HEAD，未反映 dirty 模块；源 verdict 也未充分携带实际判官字节身份。

修复：接线族固定 ID 集必须齐全，健康控制成立，负例必须命中规定规则；负例走正式判官/合并器 CLI 同一路径，使用相同输入清单与校验逻辑。绑定判官/合并器实际代码摘要及 dirty 状态、自测输入和输出摘要。A0 继续负责采集版本，不能回退为强制判官版本等于采集版本。

### F07 — 业务 case 重算过弱，允许无关键业务事实的 PASS（高）

judge.recompute_case 的通用正/负例判断主要依赖字符串或任意 evidence；并非冻结断言的逐项重算。三个离线反例 judge_events 均返回 []：R03 只有 PASS 终态与 reason='identity matched' 的 BROKEN probe，无 resume/reset；R05 用 BIN_FULL 作为拒绝原因替代竞态 token 失效；K01 仅 slot id、任意 oracle_legs={'invented':'PASS'} 与 confidence_ratio，无候选坐标/地图/known-free 证据。身份只排查 epoch=None/truncated 两种字符串，不验证 backend/epoch/generation/revision/token 全关联；deadline 字段缺失亦跳过。K01 只读最后一条 oracle row、候选 sample，未独立复算全候选几何。

修复：按既有冻结 V1/V2 矩阵建立每 case 的 typed 断言和必需证据；R03 六步、R05 停靠/失效/commit、R12 重启恢复须有精确身份与顺序 join；拒绝原因不得用任意负结果替代；deadline 必需且时钟域明确。候选全载荷、地图/支持/unknown/间隙及 frozen policy 必须支持独立 oracle，不能只信在线 oracle_legs。跨请求或旧 probe 不得补齐当前失败窗口。若载荷已留档先离线重算；确实未采到的事实具名 NE，再确定最小补采单元。

### F08 — A5 回归清单缩水、计数和摘要不核验（高）

_regression_gate 动态接受 TEST_SELECTION 中标 contract-required 的任意集合，只要求至少一个 suite、有 testcase、无失败。没有独立必需 suite/nodeid 集、期望计数、junit/log SHA 校验。实测只有一个 unrelated testcase，collected=100、junit_sha256='wrong'，仍 PASS。删除必需 suite 或将 scope 改 supplementary 可逃避该门。

修复：绑定冻结 TEST_SELECTION 摘要和必需 suite/nodeid 集、预期计数（子测单列），检查实际 junit、日志摘要及测试版本。每个必需项不得删除、改 scope 或被单个绿测试替代；缺历史非必需工件仍按原约定具名保留，不扩大本轮回归范围。

### F09 — A5 重放只信布尔摘要和未关联原因串（高）

_replay_gate 信任 REPLAY_RESULT 的 verdict/inputs_unchanged/same_category，只要求任意事件 reason 含 VALIDITY_GATE_CLOSED。没有独立检查输入前后实际摘要、原 case 与 replay 的身份/类别 join、终态或消费路径。实测仅三个布尔/状态字段，加一行没有 case 的 reason，未提供任何输入，也 PASS。

修复：核对原 case/重放 case、输入载荷摘要前后与冻结期望、请求/终态/类别原文及实际消费路径；不能凭自报 bool 或无归属字符串通过。保留已约定失败重放范围，不扩成全矩阵重放。

### F10 — 错误输入处置和报告语义不稳定（中/低）

非 selftest 下 --reuse-map/--out 未设必需；空 verdict 集、格式错或类型错可直接异常；json 默认解析重复键会覆盖前值；_check_run_binding 的 set 丢失重复性（虽后续 A5 可挡，不是唯一入口绑定）；缺结构化明细生成 'FAIL: ... NOT_EVALUATED' 混合字符串而非声明的 NE。模块注释仍写旧复用 run01/180、A1 旧绑定等，影响维护。以上不都产生假绿，但会使自动化状态和排障不稳定。

修复：入口统一 schema 校验、重复键/来源拒绝、异常转为具名 INVALID_DATA/NE 且非零退出；完整问题列表落盘，摘要允许截断但不能丢审计信息。校正注释。工具修复按职责拆成来源解析、内容核验、case 断言、门聚合，避免继续堆字符串规则。

## Verification

可重复执行：`python3 docs/status/evidence/occ_grid_consumer_compat_20261105/review_full_v4/controls.py`。脚本只读真实源判定，使用内存副本和 TemporaryDirectory 构造变异。包含健康控制、A5 结构、来源/影子账本、A0/A1、case 语义、子步骤、回归、重放控制。RESULTS.json 保存观察；返回 [] 代表 judge_events 未发现问题，null 代表来源绑定未拒绝。

大多数反例直接调用真实核验函数，明确不是完整 CLI 验收；其中 cli_unbound_bare_terminal_ledgers 实际调用完整 merge_verdict CLI，exit 0 且 ALL_PASS。没有运行 ROS、修改产品、覆盖旧 run/判定，也没有重算全部真实 CAS；本次不能声称真实归档全载荷已经独立认证。

## Acceptance

统一修复一轮，顺序和停止条件如下，避免继续单点修补：

1. 先冻结 schema 与内容绑定（F01/F02/F04/F05/F10），使证据来源、输入闭包和门状态可靠。允许迁移历史格式，但字段不得靠猜测补绿。
2. 同轮补齐正式判官的断言与聚合（F03/F06/F07/F08/F09），每个冻结要求对应明确输入、检查函数、错误码；未实现断言显式 NE。
3. 将本文件反例转成正式 CLI 的磁盘变异控制。每个负例必须非零退出、命中对应 rule/对象、all_pass=false；同来源健康对照及合法局部替代必须通过。必须覆盖缺失/未知/矛盾/重复/串源，以及局部与全局故障组合，不能只验单个 helper。
4. 从同一修复版生成 A1 工件，绑定实际判官和合并器字节；对 run02/run03 原归档离线重判到新目录，再合并。完整输出原有三 FAIL 的替代关系和所有历史失败，旧输出原样保留。
5. 若原始证据足够且全部新门通过，收口候选兼容验收；若欠载荷，只列具体 case/阶段/缺字段，给最小补采矩阵再执行。禁止直接全量重跑、禁止后补文字替代历史观测、禁止为通过改变冻结业务期望。

这是本次范围内全部已确认和静态定位的问题清单，不能保证整个软件不存在其他 bug。后续评审以这份清单的实现和控制矩阵整体检验，不再以仅修上一个反例作为完成标准。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/plans/OCC_GRID_COMPAT_G2_CLOSE_GAPS_20261106.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_full_v4/controls.py
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_full_v4/RESULTS.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run02/VERDICT_v2/VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run03/VERDICT_v2/VERDICT.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/a0_verify.py
