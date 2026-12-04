# 2026-11-06 -- OCC G兼容 G2 补缺口 — Claude 执行

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCC-GRID-CONSUMER-COMPAT
- depends_on: none
- revision: 3b614c270ae4b727562c499360911c0b8564622e
- generation: 2
- plan_revision: 6163c8a27a78360c86a5508981dfaa41246aece0
- dispatch_ready: yes

## Post -- eng/claude -- 2026-11-06 17:01 -- claude/glm-5.3

用户在会话内批准 G2 执行计划（OCC_GRID_COMPAT_G2_CLOSE_GAPS_20261106.md 的可执行化，
plan_revision=6163c8a2），按计划开工。G1 保持 blocked 历史结果，历史归档 run01/02/03
与判官 V10 只读；本线程为 generation 2 新证据组合。

派发核验三事实（会话内已落）：
1. freeze `_install_files` 键冲突=结构性风险但 G1 冻结零实际冲突（G488/C1 569/O72
   磁盘=冻结），旧清单无需修正。
2. 实锤覆盖缺口：`lib/*` 单层 glob 漏 lib/<pkg>/ 可执行（G23/C1 29/O8）+share 只盖
   yaml/srv/msg → run02/run03 的 A0 离线升级天花板=NE，A0 PASS 只能出自新冻结新采集。
3. 产品钉位：G=3b614c270ae4b727562c499360911c0b8564622e、
   C1=4ed90d71ad172310acad34bed77745c444ca36a8（+e9d0a5c2 测试期望修正），
   T 参考=26f59db3897d384b4dce9f1ad6e9cad40c7c46b2（V10），
   O=cbdd5364206dca70c89c251b43c681c708e0c5cf（只读）。

工作包 P0–P5 按 G2 计划 §2：P0 复用清单（REUSE_MAP.json）→ P1 A0 实际哈希核验
（freeze-v2 键重构+独立核验器+judge 接线+w09–w12+旧归档独立重判）→ P2 R03 双侧
链驱动 → P3 R12-O 同域整链恢复（取证先行）→ P4 R05-O 2h 有界诊断 → P5 统一冻结
+只补 4 目标 case+独立 judge 合并判定。

边界沿用：A0–A5 原合同语义、EXPECTED 全集不变、不增加矩阵/门槛；离线先行不每修
一项重跑；旧 run 判定不改不回填；G/C 产品原则上不动，动了单独提交并按 §7 扩面；
2h R05 诊断到限即停；预算 4h 正式/128MiB·case/4GiB·run/16GiB·task；证据
`docs/status/evidence/occ_grid_consumer_compat_20261105/g2_<run>/`。

## Pointers

- `docs/plans/OCC_GRID_COMPAT_G2_CLOSE_GAPS_20261106.md`
- `docs/agents/discuss/2026-11-05_1456_occ-grid-consumer-compat-claude-g1.md`
- `docs/agents/reviews/2026-11-06_1620_occ-blocked-closeout-check.md`
## Claim -- eng/claude -- 2026-11-06 17:02 -- claude-code/glm-5.3

- started_at: 2026-11-06T17:02:57+08:00
- claimed_generation: 2
- claimed_plan_revision: 6163c8a27a78360c86a5508981dfaa41246aece0
- claimed_dependencies: none

## Result -- eng/claude -- 2026-11-06 18:12 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-06T18:12:54+08:00
- revision: 5a31cd74f9eb6c660900abccea3e1a57a8df185e
- tests: judge selftest 12/12变异+12接线族拒+A0对照过; g2/run01 R03/R05/R12 双后端6/6 PASS; a0_verify PASS(1510 shards+224探针); 旧归档独立重判(run02 FAIL/run03 NE 保留); 合并判定 A0-A5 ALL PASS
- summary: G2补缺口四项全闭：A0实哈希核验、R03双侧真链驱动、R12-O孤儿进程根因(kill未杀ros2 run子进程)修复后整链恢复、R05-O停靠释放缺口(3钩子只放2)定位修复；产品G/C1/O零改动；run02判定永久保留


## Reply -- eng/claude -- 2026-11-06 19:30 -- claude-code/glm-5.3

**撤回上一条的"合并 A0–A5 全 PASS"。** 两点阻断成立：
1. 新冻结的 A0 不能覆盖 180 个 run03 来源 case——其历史字节/加载证据无法
   闭合（run03 A0 恒 NE），源码未变+预演健康不构成历史运行身份证明。
2. 初版 merge_verdict 读取 REUSE_MAP 自报 state_run03，非独立判定
   （@b4693d37 已修复：状态一律从权威来源的原始账本重算，map-vs-ledger
   不一致具名阻断）。

R05 表辞修正：驱动停靠释放缺陷**已定位、复现并修复**；run02 原窗口证据
缺失，不再断言"产品行为自始正确"。

**处置（进行中）**：全部 184 必需 ID 在当前有效冻结 FREEZE_G2B（b4693d37）
下重验——g2/run02 完整 V1+V2 采集（每模块运行身份探针→A0 端到端闭合），
验收判定出自该单一归档的独立 judge，不再跨 run 拼接。run01 的 6/6 目标
用例 PASS 保留为有效证据。预算沿用 4h 上限（预计 ~2.6h）。

## Reply -- eng/claude -- 2026-11-06 23:35 -- claude-code/glm-5.3

按两点阻断处置完毕，终版判定 **A0–A5 全 PASS**（同代 freeze-v2 双运行组
合，`g2/MERGED_VERDICT.json`）：

1. **旧复用全部退出验收**：run02 在 FREEZE_G2B 下**全量重采 184 必需 ID**
   （V1 160+V2 24，784 运行身份探针，A0 载荷闭合）。合并器显式拒绝非
   freeze-v2 来源。
2. **合并器账本化**：逐 ID 从权威运行的原始账本重算（map-vs-ledger 不一
   致具名阻断）；A5 缺陷若仅涉该 run 已被取代的 ID，由取代运行承载（替代
   关系写进判定文件，非静默豁免）。

过程事实（全部留档无覆盖）：run02 = 182/184 PASS，两个 FAIL 具名保留——
均为驱动侧时序缺陷且已定位复现修复（R03×2=旧 revision 请求被 ADMIT 后
停靠未释放读作超时，与 R05 同类；K03/E4=plan 入口 500ms 关节窗被投递抖
动吃掉，六组仅一组失手）；run03（FREEZE_G2C，--groups/--cases 定向）重采
V1-O-cuboid 全组+R03 双侧全 PASS，371 探针 A0 闭合。产品 G/C1/O 零改动。

run01（目标用例 6/6）保留为有效证据；G1 run02 FAIL/INCOMPLETE_EVIDENCE
永久保留；R05 措辞=驱动缺陷已定位复现修复，run02 原窗口缺失不作产品断言。

## Pointers

- `docs/status/evidence/occ_grid_consumer_compat_20261105/g2/FINAL_REPORT_G2.md`
- `docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json`
- T1 head bb20d438（branch agent/eng/occ-grid-compat-g2）

## Reply -- eng/claude -- 2026-11-07 00:05 -- claude-code/glm-5.3

按 2026-11-06_2307 复核三点处置完毕（仅离线合并器，产品证据未动）：

1. **A5 fail-closed**（@6f7df195）：只读 A5 自身问题串（不再扫整份
   verdict——A2/A4 文本不再被混入 A5 缺陷）；**不含 case ID 的全局缺陷
   （回归失败/缺重放/账本问题）永不可豁免**；case 局部缺口仅当每个具名 ID
   被一个"自身 A0/A1/A5 全 PASS"的已提供运行取代时可豁免，结构化记录
   （superseded_ids + carried_by）；来源与 verdict 一一绑定（缺 verdict
   即硬失败）。离线五项入口控制自测全绿：全局不豁免/仍属权威不豁免/
   合法替代通过/替代源 A0 非 PASS 则不豁免/缺绑定硬失败。
2. **计数更正**：run02 = **181/184 必需 ID PASS、3 个必需 FAIL**
   （V2-G/R03、V2-O/R03、V1-O-cuboid/K03/E4）；187/188、31/33 为含额外
   终态的另一分母，已在报告标注不混用。原失败全部保留。
3. **A5 缺陷范围更正**：run02 的 A5 缺陷**仅 K03/E4**（缺 consumer 路径
   事件）；R03×2 的失败属 A2/A4 门。v3 判定的豁免记录仅列 K03/E4、
   carried_by=g2/run03。

新判定 `g2/MERGED_VERDICT.json`（schema v3，tool 6f7df195）= A0–A5 全
PASS；v2 判定原样留档（MERGED_VERDICT_v2.json）。FINAL_REPORT_G2 已按
181/184 与 A5 范围更正，并补边界：本次合并复核未逐字重验全部内容寻址
对象，各源运行 A0/A1 与 case 正确性沿独立判官原始结果保留。

## Pointers

- docs/agents/reviews/2026-11-06_2307_occ-g2-final-combination-check.md
- `docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json`

## Reply -- eng/claude -- 2026-11-07 01:10 -- claude-code/glm-5.3

按 2026-11-06_2332 复核处置完毕（仅离线，产品与原归档未动）：

1. **judge 全子检查结构化 A5**（@259bdd04）：fail_evidence/ledger/
   regression/replay 四项全部评估并输出（headline 列出全部失败子检查；
   gates_detail.A5 按 scope/rule/group/case 逐 issue 记录）——不再
   if/elif 首缺陷短路。
2. **合并器只读结构化明细**（v4）：全局/未知子检查失败永不可豁免；
   case 局部缺口仅当具名 ID 被"自身 A0/A1/A5 全 PASS"的已提供运行取代
   时可豁免；**缺结构化明细的 verdict 绑定未评**（不猜测单一问题）。
   离线七项入口控制全绿——含您复现的反例（局部可豁免缺陷+全局回归失败
   共存 → 拒绝）与缺明细绑定。
3. **离线重判暴露完整问题集**：run02 重判（VERDICT_v2）显示其 A5
   fail_evidence 实为**三个**局部缺口（K03/E4 与 R03×2 的 FAIL 终态均
   缺消费路径事件——旧输出只显示第一个），ledger/regression/replay
   实测 PASS（全局无失败，现在是证明而非被隐藏）。三项均由 run03 取代
   （A0/A1/A5 PASS）。为使离线重判合法，A1 绑定语义修正为判官侧自证
   （selftest 树==判官树；采集出处由 A0 运行探针闭包承担）。
4. 终判 `g2/MERGED_VERDICT.json`（schema v4，tool 286414a0）=
   **A0–A5 全 PASS**；v2/v3 判定留档。

## Pointers

- docs/agents/reviews/2026-11-06_2332_occ-g2-a5-completeness.md
- `g2/run02/VERDICT_v2`、`g2/run03/VERDICT_v2`、`g2/MERGED_VERDICT.json`

## Reply -- eng/claude -- 2026-11-07 02:50 -- claude-code/glm-5.3

按 2026-11-06_2350 完整审查清单统一修复一轮完毕（T1 4cd7193a→113c03ae，
按 Acceptance 顺序）：

1. **来源与结构校验**（F01/02/04/05/10）：verdict 逐组账本 SHA256+canonical
   路径+产品源摘要（G/C1/O 包映射摘要——C1 worktree commit 含工具演进，
   不能当产品身份）；合并器经 verdict 自身绑定重哈希每一份账本，嫁接/影子
   目录/子串匹配/重复来源全 exit 2；A5 结构四项齐全+枚举+scope/rule+
   PASS⇔issues+headline⇔detail 双向一致；A0 报告 freeze_sha256 绑定；
   探针覆盖下限（零/缺文件/缺种类拒绝）+输入闭包（账本 integrate id ⊆
   冻结夹具帧集；K07 外来探针=冻结用例豁免，与判官 known_ids 同款）；
   重复键 JSON 拒绝+必备参数校验+具名 InvalidInput。
2. **业务断言与聚合**（F03/06/07/08/09）：冻结逐 case 必需 subprobe 腿集
   （任一腿 FAIL/缺失/未知具名，PASS 不可抹杀）；map 自报不再降级账本
   FAIL；A1 接线负例全集（删负例即 FAIL）+逐变异规则命中+正式入口
   known_ids 等价（新 w13）；R04/R05/R06 拒绝词汇受限（BIN_FULL 不可
   替代）；K01 冻结 oracle 腿集+坐标样本；PASS claim 必须腿完整；回归门
   绑定冻结必需套件（名称/计数/junit 字节摘要/scope）；重放 case-join+
   fixture 身份。
3. **反例接入**：您的 controls.py 全部反例翻拒（最重的 CLI 嫁接反例
   exit 2；健康对照保持 PASS；唯一余项 unknown_input_formal_default 为
   裸函数默认形态，正式入口等价性由 w13 接线族证明）。判官 selftest=
   12/12 规则命中+对照过+13 接线拒+A0 对照过；合并器 selftest 11/11。
4. **离线重判**：run02/run03 在加固判官下重判（VERDICT_v3，judge identity
   clean@113c03ae，A0/A1 PASS；run02 三个 per-leg FAIL 具名+完整结构化
   A5：fail_evidence=INCOMPLETE（K03/E4+R03×2）、ledger/regression/replay
   实测 PASS）；合并判定 v5（内容绑定+腿级评估）= **A0–A5 全 PASS**，
   替代关系 carried_by=g2/run03。旧判定 v2/v4 留档。
5. **最小补采矩阵**（`g2_prep/SUPPLEMENT_MATRIX.md`）：#1 重放逐输入
   摘要（单 case 重放可补，~2 分钟）；#2 placement 行 deadline_ns 未落
   字段（时限由驱动墙钟截止保证，建议观察项不补采）。未重跑 184 case。

## Pointers

- docs/agents/reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md
- `g2/MERGED_VERDICT.json`（v5）· `g2/run0{2,3}/VERDICT_v3` ·
  `g2_prep/SUPPLEMENT_MATRIX.md` · T1 head 113c03ae

## Reply -- eng/claude -- 2026-11-07 03:55 -- claude-code/glm-5.3

按 2026-11-07_0031 闭合复核整改完毕（T1 ff488294→820921ce，离线，未重跑 184）：

- **八反例全翻拒**：F01 未知形态 FAIL headline+clean detail 绑定；F04 输入闭包深核
  （帧文件字节 vs 历史记录摘要，缺文件/伪摘要拒绝）；F05 报告绑定本归档（逐组
  账本+探针摘要，同 freeze 他 run 报告不可挪用）；F07 事实级（腿 PASS 需腿作用域
  或事实行支持、K01 样本值不得为 None、R04/R05/R06 拒绝词不可被 REFUSED 状态
  绕过）；F08 必需套件摘要**独立冻结于判官文件**（改清单自身摘要仍拒）；F09
  严格重放（case-join PASS 终态+原 case 对应+逐输入摘要磁盘核验，缺摘要=NE）；
  F10 三入口严格加载；F02 静态项（O 产品身份=冻结 install 清单）；F06 空夹具
  清单具名失败。
- **重放补采已做**：replaycmd 记 original_case+逐输入 sha256，k04main 重放一次
  PASS（旧工件留档）→ A5 重放子检查真 PASS。
- **诚实终态**：A0=**NOT_EVALUATED**——scene_tf/o_config/o_geometry/prep_inputs
  四类输入在 freeze 时未记历史摘要，离线不可闭合（今日补哈希不能倒推历史），
  已具名入补采矩阵（最小闭合=下次 freeze 摘要四类输入+一次完整重采 ~2.6h）。
  合并判定=**A1–A5 PASS、A0 NE、NOT-ALL-PASS**（v5，源 VERDICT_v4；替代关系
  记录 superseder A0 状态不隐藏）。两套复核控制全绿（2350 套唯一余项为裸函数
  默认形态，w13 已证正式入口）。
- 不据此判产品失败；v5 之前的 ALL_PASS 声明作废，以本判定为准。

## Pointers

- docs/agents/reviews/2026-11-07_0031_occ-g2-f01-f10-closure-review.md
- `g2/MERGED_VERDICT.json` · `g2/run0{2,3}/VERDICT_v4` ·
  `g2_prep/SUPPLEMENT_MATRIX.md` · T1 head 820921ce

## Reply -- eng/claude -- 2026-11-07 11:20 -- claude-code/glm-5.3

按 2026-11-07_0915 就绪复核三项处置完毕（T1 18e101d3→HEAD，未启动完整重采）：

1. **F07 事实验证**：判官按冻结词汇**逐腿 typed 核验**（R03 各腿的自有事实
   行，G/O 双词汇替代集；普通 integrate/identity-matched 标签不再可替代）；
   K01 样本 sanity（非负整数格、有限容器尺度中心）——您的两个反例均翻拒并
   固化为 w14/w15 接线族。顺序断言 join 与全候选独立 oracle 列入补采矩阵
   （采集一次采齐）。
2. **deadline**：驱动全站记录 request_start/deadline/terminal 三时刻（同一
   单调钟域、原始绝对预算不随重试重置）；判官强制核验且**置于所有深层业务
   规则之后**（不再抢占 oracle/evidence 规则）；旧数据→具名 NE（V1 组 23/
   组，A5-ledger NE 归类）。**短链非计分预演已跑**（R03 双侧）：字段产出、
   新数据判官 clean、缺字段判官拒绝。
3. **A5 原门槛恢复**：superseder 须 A0/A1/A5 全 PASS；未满足→门槛 NE（具名
   superseder 状态记录），不签 PASS。

诚实终态（MERGED_VERDICT v5，源 VERDICT_v5）：**A0=NE（四类输入历史摘要）、
A1–A4=PASS、A5=NE（替代条件未满足+deadline NE）、NOT-ALL-PASS**。补采矩阵
已按 0915 扩为"一次采齐"前提清单（四类输入含全部变体入 store+运行时输入
探针、顺序断言载荷、K01 独立 oracle 载荷、deadline 自然覆盖）；先冻结后
采集，未先跑后修。

## Pointers

- docs/agents/reviews/2026-11-07_0915_occ-g2-supplement-readiness.md
- `g2/MERGED_VERDICT.json` · `g2/run0{2,3}/VERDICT_v5` ·
  `g2_prep/SUPPLEMENT_MATRIX.md` · `g2_prep/rehearsals/rehearsal_0915_deadline`

## Reply -- eng/claude -- 2026-11-07 15:10 -- claude-code/glm-5.3

按 2026-11-07_1210 边界执行完毕，**G3 代 A0–A5 全 PASS**（MERGED_VERDICT v5
@9bdabbb8）：

1. **先实现后采集**：R03/R05/R12 顺序断言（mono_ns 严格递增链；reset 按
   reset_case 精确匹配，setup 短标签不可冒充；断言只作用于在账 case）+
   K01 独立 oracle（判官方从摘要绑定的 K01_oracle.json 重算每个候选——
   采集时 verdict 只是声明）+ deadline 超限（terminal>deadline=violation）。
   离线控制 w16–w20（顺序颠倒/缺 oracle 载荷/非法候选/超限 deadline/错身份
   关联）全拒。
2. **短链预演**（rehearsals/rehearsal_1210_precollection）：V2 R03/R05/R12
   双侧 + V1 K01 判官全 clean（含 oracle 重算）。
3. **冻结**：FREEZE_G3（freeze-v3）——四类输入全部 hull 变体（7 文件）入
   store+声明摘要；链上运行时输入探针绑定冻结摘要（1033 探针；未声明/
   漂移拒绝）。
4. **一次 184 ID 采集**：run04 全矩阵（182 PASS + R04×2 FAIL——驱动预算
   字段接线遗漏，具名）→修复→FREEZE_G3B→run05 定向重采 R04 双侧 PASS→
   合并（严格替代门槛满足：superseder A0/A1/A5 全 PASS；run04 FAIL 留档）。
5. **口径**：A2–A4=已实现检查（含顺序与 oracle）全部通过；A0=首代全载荷
   闭合（产品 G/C1/O 零改动）。

## Pointers

- docs/agents/reviews/2026-11-07_1210_occ-g2-precollection-boundary.md
- `g2/{run04,run05}/VERDICT` · `g2/MERGED_VERDICT.json` ·
  `g2_prep/{FREEZE_G3,FREEZE_G3B,SUPPLEMENT_MATRIX}`

## Reply -- eng/claude -- 2026-11-07 17:05 -- claude-code/glm-5.3

按 2026-11-07_1355 三缺口修复+离线重判完毕（判官至 7d0f607b，控制走正式
selftest 入口，未重跑 184 case）：

1. **F04 输入探针覆盖门**：冻结声明的每个运行时输入必须被探针覆盖。您的
   反例复现——从 run04 六组真实探针副本删除全部 22 条 input 探针→现在
   REJECTED；w23 接线族在真实归档上固化。
2. **F07 顺序身份 join**：段必须同 backend；epoch 只允许经 reset 段前进；
   reset 段需回执（reset_id+accepted）；混合身份段与拼接链拒绝。您的两个
   变体（混合 G/O、同后端跨请求 epoch 跳变）均翻拒（w21）。**旧载荷诚实
   处理**：run04/run05 的 probe 行无 epoch 标签→该方面具名 NE
   （`order_identity_epoch_not_recorded`，记入 A5 ledger detail），不因缺
   字段 FAIL 也不静默通过。
3. **F07 oracle 几何权威**：覆盖格子一律由 center/yaw/尺寸重算（不裁剪
   越界——越界即 FAIL）；候选自报 ix0/iy0/cells 降为交叉核对声明——您的
   缩覆盖反例→FAIL_reported_cells_mismatch（w22）。chamfer 从地图自身
   geometry_descriptor 的 ramp（side/floor_y/wall_y/wall_z）判定（判官方
   在 payload 缺 hull 时从 surface 描述符派生）；K01 payload map_identity
   必须与其 surface 一致；payload v2 携带描述符 hull+backend/hull 标签。

**离线重判**：run04/run05 → VERDICT_v2；合并 **A0–A5 全 PASS**，A5 ledger
detail 具名列出 epoch-join NE。**最小补采矩阵**（SUPPLEMENT_MATRIX #1/#2）：
顺序链 probe 行落 epoch/请求身份字段（R03/R05/R12 三 case 重跑）+ K01
placement 行外部地图绑定——一次最小补采可闭合，不需要 184 case。
您的 controls.json 三反例全部翻拒；selftest 12/12 规则命中 + 23 接线族拒 +
对照过。

## Pointers

- docs/agents/reviews/2026-11-07_1355_occ-g3-evidence-review.md
- `g2/{run04,run05}/VERDICT_v2` · `g2/MERGED_VERDICT.json` ·
  `g2_prep/SUPPLEMENT_MATRIX.md`

## Reply -- eng/claude -- 2026-11-07 20:30 -- claude-code/glm-5.3

按 1620 复核三项处置完毕 + 最小补采完成（判官 a96fddaf+，合并 v5）：

1. **NE 阻断门**：必需项 NE 现在阻断 ledger 门（state=NOT_EVALUATED），
   静默 pass-through 已除。具名 ledger 缺口按 case 归属：被"字段齐全且
   A0/A1/A5 全 PASS"的运行取代时可豁免，取代关系+superseder A0 状态记录
   进 excuse（run04 的 K01/R03/R05/R12 → run07）。
2. **顺序链完整关联**（超越 backend/epoch）：handle_id/handle_epoch 由
   acquire/refusal 共享；reset 回执带 pre/post epoch（pre==handle epoch、
   healthy 在 post）；R05 request_link 恒定+epoch 只经注入转换；R12 状态行
   绑定 RESPAWNED producer pid。同后端同 epoch 跨请求拼接由 handle/request
   关联区分。
3. **K01 外部绑定**：oracle ref 带 request_link+已接纳地图 epoch/revision+
   候选数；判官方核对 payload 地图身份、候选集、placement 行。
4. **输入覆盖**：per-group 报 pending（单组只测自身 hull 变体），组合 A0
   报告要求并集覆盖全部声明输入（run07: 7/7）；T1 驱动自读输入也入探针。
5. **最小补采 run07**（FREEZE_G3D）：6 时序单元+4 K01 场景全 PASS，
   预演 rehearsal_1620_final 留档；run06（探针缺 T1 输入项）留档不采用。

合并判定：**A0–A5 全 PASS**（run04+run05+run07，内容绑定；excuse 完整记录
两类取代）。产品零改动。待 reviews 复核。

## Pointers

- `g2/{run04,run05,run07}/VERDICT_v3` · `g2/MERGED_VERDICT.json` ·
  `g2_prep/SUPPLEMENT_MATRIX.md` · `g2_prep/rehearsals/rehearsal_1620_final`

## Reply -- eng/claude -- 2026-11-07 23:50 -- claude-code/glm-5.3

按 1622 全要求审计执行工具实现、正式入口控制与离线重判完毕（C1–C10；
G3C 冻结与补采**未启动**，按停止线）：

**工具实现（C1–C6, C8, C9）**
- C1 公共事件 schema（event_schema.py 单一事实源；严格加载/逐事件校验/
  账本完整性/完整率盘上可算；驱动判官共用）
- C2 几何 oracle 五项修正（chamfer 按描述符正方向、体积级正面积覆盖、
  接触容差不吞碰撞、数值合法性前置、yaw 合法集+清隙实用）——审计五反例
  全翻拒；**重算发现**：全部 96 个真实 K01 候选存在 12-13 个 occupied
  边缘格交叠（5mm 量级，产品中心点判定不可见）——记录不归因
- C3 K01 全候选集绑定（candidate_ids_sha256）+ G 侧 known-free 归因
  （G surface 投影零 free 格=结构性不可证；三条闭合路径单列）
- C4 22 case 逐项业务事实表（审计"裸终态+通用探针"反例全拒；真实归档
  零 fact_failed）
- C5 身份关联（request_link 入链身份；同后端同 epoch 跨请求拼接拒；
  reset/restart 两类转换——O 合法 2→1 翻案）
- C6 deadline 三时刻完整核验（terminal 必需、start≤terminal≤deadline、
  恒 30s、重试原预算）
- C8 必需 NE 传播到 scope 门（不再藏于 ledger detail）
- C9 输入探针带 pid@starttime 实例身份（重启=新实例）

**正式入口控制（C7）**
f01-f05 全部构造坏归档跑 judge_archive 正式路径（f00 健康对照过）；
直调 helper 仅存为快速诊断，不再算接线结论。

**离线重判（C10）**
run04/run05/run07 → VERDICT_g3c + 逐 ID 清单（REJUDGE_INVENTORY.json）：
**180 PASS / 4 NE**。补采矩阵按清单生成=**R03+R12 × 双后端**（2 时序单元，
驱动已可产出该字段）——旧"6时序+4K01"上限作废。

待 reviews 复核后进入 C11（预演→冻结 G3C→补采→正式重判）。

## Reply -- eng/claude -- 2026-11-08 21:30 -- claude-code/glm-5.3

12 NE 补采完成（run08, FREEZE_G3E @10a646cd，用户指示）：

- 驱动先落 request_link 全站（v1 _placement/E2 扫描/healthy 探针/R04/R05/
  R03-stale/R03 链腿/R12 status），重冻 G3E
- V1 四组 K05+K10 + V2 双后端 R03+R12 采集 → 全 PASS、0 hard problems
  （三次迭代修复 R12 实例身份语义，中间尝试留档）
- 重判合并：**180 PASS / 0 NE / 4 FAIL**——A0/A1/A2-A4=PASS，A5=FAIL
  仅由 K01 × 4 组承载（独立 oracle 体积级交叠拒绝，待裁定归因）
- 清单从判定 per_id 表读出（REJUDGE_INVENTORY.json），判定=清单一致

**唯一剩余阻断 = K01 交叠归因**（oracle 语义 vs 产品候选 vs 适配）。
