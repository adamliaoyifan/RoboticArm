# ULD 进场观测工程修复与实测

当前结果：**修复已提交并验证；进场全体积覆盖未通过，完整装箱链未跑通。** 本报告不签发独立验收放行，也不改变 Claude g1 或历史产品判定。

## 目标、权限与输入

用户要求直接由工程接手，不再次派发：每只空 ULD 进场时完成一次可信观测，再推进单箱、原三箱及混合箱序；禁止为通过而改判定、伪造 free 或使用作弊输入。工程任务 Q-20261125-2，计划提交 `211df28d0888df5e14f048ace26dc908fe375b20`。用户后续确认仅有仓库 `airport_container_real` 模型，没有提供独立实测/CAD 或核验空场记录。

首案复用原字节 `27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4` 的有效非运动预演。两个修复版本分别使用新的干净 worktree、官方生产构建、安装检查、工程输入冻结和 fresh rehearsal。所有仿真串行、domain7，无计分重试。工程运行有用户直接授权；不存在、也未制造 `reviews_live_release.json`。这与独立 Claude 验收不同。

保留原门槛：完整身份绑定的 surface/volume、全部 533,700 活跃格零未确认、最多四次观测、600s 共享预算、120s 返回保留、既有更短规划/RPC 时限、安全间隙、支撑及 unknown 语义。已知 occupied 计入已调查，但不表示可放置。不存在任何 P2/P3 授权写入或无证据置 free。

## 三次工程案例：失败逐次保留

| 案例 | 产品版本 | 实际观测 | 最终 unknown | 进场判定 | 采集 / 残留 |
|---|---|---:|---:|---|---|
| survey01 | 27f53afd | 四次及返回均完成 | 28,402 | ENTRY_SURVEY_INCOMPLETE | complete / 零 |
| survey02 | ff7d910e | 排序超时，未发出视角动作 | 未完成最终覆盖 | ENTRY_SURVEY_INTENT_DEADLINE | complete / 零 |
| survey03 | 3a4d9cec | 四次及返回均完成 | 10,751 | ENTRY_SURVEY_INCOMPLETE | complete / 零 |

三案 failure_window 均 PASS，LiDAR evidence 均 complete=true，missing=[]。没有发出 Prepare、没有产品箱样本。单箱、原三箱、混合箱序及容量本轮全部 `not_evaluated`。不能将这些门未被触及解释成产品通过，也不能因排序修复通过而宣称容量/可靠性提升。

survey03 总 runner 墙时 101.480s；survey 从开始到拒绝 39.919s。四视角的阶段耗时含对应观测/采集，不可再与这些子项重复相加：

| 视角 | 实测新增确认格 | 单次阶段墙时 |
|---|---:|---:|
| entry_d1_u2_v1 | 455,945 | 10.290s |
| baseline | 31,241 | 7.780s |
| entry_d2_u2_v1 | 8,564 | 7.939s |
| entry_d2_u2_v2 | 2,385 | 4.919s |

返回后最后一次完整捕获又确认64格，最终 522,949/533,700 已确认，10,751 未确认。该比例是调查证据覆盖率，不是空闲率、合法箱中心比例或容量。两次完成案例是各一个 fresh world，不是配对成功率试验；有限差值不能外推可靠性。carry/执行/优化耗时在本轮没有样本，不能填零。

原始调用、实际关节种子、原生 IK 请求/响应、MoveGroup 目标/结果、完整地图页、每次 lease 身份及阶段记录均在各案 `driver/manifest.json` 及对应 CDR；launch/model 在各案 `runtime/`；失败主题窗在各案 capture 工件。`summary.json` 由 `summarize.py` 从这些产物生成。

## 已完成的代码修复

1. **ff7d910ef584b602007d24bd07dcf4c9673a53f7**：进场专用27个几何视角提案，来自当前开口宽高与标定 standoff；三档距离、横向三点、三个高度，保留最多四次实际观测。先从真实剩余 unknown 中采样，再做上限1200的预测抽样，避免全域格点采样漏掉细条盲区。旧 startup/P1 提案不变。提案和预测均不授予运动权限。
2. **3a4d9cec6efd0a79e081378edca7acd6f67b611a**：修复上述扩池带来的排序开销。用同样 FK/FOV/开口/公开 box、不扣自身网格遮挡的廉价可见性作为上界，再按上界做分支限界，只对仍可能胜出的候选算完整自身网格遮挡。最终仍按完整分数、关节行程、原序号排序。没有把乐观上界作为最终得分或安全证明。记录 coarse/fine 进度与实际测量关节种子，便于失败重放。

职责保持分离：geometry 模块负责提案和可见性；entry selector 负责排序；survey scheduler 负责预算/实际收益/停止；native IK 与全臂 guard 负责运动准入；O owner 独占空间证据。没有把逻辑继续堆入主 driver，没有新增 ROS IDL、静默重试、硬编码关节位形或实例专用清图规则。

## 验证及证明边界

- 第一版 focused 28/28；安装态回归355/355，零失败/错误/跳过；生产15包构建 exit0；安装300项通过；fresh rehearsal STARTUP_READY34.898s。
- 第二版 focused31/31；安装态回归358/358，零失败/错误/跳过；生产15包构建 exit0，85.957s、concurrent_changes=[]；安装300项通过；fresh rehearsal STARTUP_READY43.094s。
- 第二版 `freeze03_post.json`：6,910个受冻结输入通过；源、install、配置及受测脚本不漂移。另保留原代身份复核与第一版冻结记录。
- 固定归档输入离线对照：旧全量27次完整评分5.491s，新版一次完整评分0.506s，胜出提案与实际完整分数相同。`ranking_comparison.json` 绑定。旧现场没有记录精确 selector callback seed，复放使用归档 pre-selector scene 的静止 seed；不是对旧现场10s失败逐纳秒重现，也不证明所有输入延迟上界。后续已在边界记录真实 seed。
- survey03 live 的四次视角均完成，证明本案例不再在 selector deadline 停止；不宣称总体成功率。

精确 live 命令保存在 `run01_result.json`、`commands02.json`、`commands03.json`、各 `*.execution.json`；官方构建命令在 `build02/manifest.json`、`build03/manifest.json`。原 installed 回归只保存了 XML/log、未单独保存 argv；为补足可执行命令记录，又做了同一358 ID集合的安装态复算（非产品重跑）。其第三个调用358/358、27.55s、零失败/错误/跳过，精确ID多重集相等，122个已加载产品模块均不来自源码。前两个调用是环境发现错误，见下文，不能删去。离线复算命令及限制见 `REPRODUCE.md`。不以脚本自己的结果摘要替代原始 CDR/地图页。

## 剩余问题：有限外侧观测池不能满足本案覆盖门

`analysis05/entry_survey_unknown.png` 是完整最终 lease rev219 的三个正交投影。暗色只表示该投影没有 unknown，可能包含 occupied/inactive，不表示空闲。主要剩余区域位于舱口附近、+Y侧边与少量上下边界。

`audit_residual_views.py` 在读取实测数据前执行中心/外侧/跨面及刚体变换控制；用本案自己的 scene、相机内参、最后实际关节位形和最终 lease。27个提案中23个可本地细化。对每个细化端点分别计算相机/雷达实际 FK 原点，对未知体素的全部八角点做开口凸锥的充分分离判断：**5,575个完整未知体素被这23个端点的两传感器开口视锥共同排除**。每个格的 native key 与输入哈希保存在 `analysis05/residual_views.json`。

此结论仅限这些端点/该 seed：四个未细化提案不能判不可达，未考察全程运动射线、其他种子/端点或入舱路线；所以不能宣称物理不可观或全局无解。采样可见性并集458/1195只是预测，不能代替任何真实 coverage。直接增加驻留也没有消除上述有限端点的几何排除依据。继续简单重跑同一外侧四视角不能构成已测量的解决方案。

当前全臂观测 guard 是整个 ULD 的保守 keep-out。它保证未经调查的舱内不会被当作运动走廊，也限制了近距/入舱观察。**全体积零 unknown、仅外侧四次视角、无独立空间先验，三者的可满足性尚未建立。** 不能通过降低门、忽略遮挡格或将其重标 inactive 来解决。

用户确认的仓库模型只能用于离线比对。冻结的规划网格8,000面、物理网格2,000面，两者不同；trimesh4.11.4 处理后均非闭合网格。`model_integrity.py` 对输入复算并匹配 freeze03 哈希，保存结果于 `analysis05/model_integrity.json`。没有使用非闭合网格推断实体内外，没有将仿真模型伪称独立实测，更没有从它生成 P2 已核验 free。

## 后续收敛路径与当前停止边界

本次有界工程案例已经用完；进场门保持拒绝，装箱链不启动。后续应先解决覆盖机制与目标能否同时满足，再重新冻结，不直接投入产品计分：

1. 若继续纯传感器路线，应单独实现并验证**基于当前已观测 free 走廊的分段探索**：unknown/occupied 仍是全臂障碍，使用同一 O lease 构建观测路线的请求内碰撞场景，逐段新观测后再生成下一段。不许直接删除整个 ULD guard 就让机械臂钻入未知舱内。接入点是观测 motion adapter 与输入场景边界，不是放宽 placement 谓词；地图身份/变化的执行前复验也必须成立。这是新的路径能力，当前外侧端点审计尚不能代替其原生安全见证。
2. 对结构遮蔽体积，可由可信结构几何/P2 入场核验记录补足相应证据；当前没有这类独立输入。仅仓库模型不满足部署授权。不能用任意的“已观测百分比”替代缺失的来源。
3. 在实际 entry gate 通过后才进入 native合法carry见证→完整单箱→原三箱→混合/容量。各阶段不得互相替代；没有完成长序列就不能报告装箱上限。

本报告没有证明后续路线已可用，也没有声称在现有授权输入下全局不可能。完整链仍开放；工程修复的局部通过与产品目标未完成分列记账。

## 偏差、失败工具与防复发

- `focused01.log/xml`：首个 focused 命令覆盖 PYTHONPATH，导致 ROS/包依赖 collection error；保留后纠正环境追加方式，断言未修改。focused02才是第一版实际通过结果。
- `analysis01/diagnostic_tool_errors.json`：诊断脚本误用 selected_positions，按实际归档 selected 字段修正后才复算。原错误保留。
- `analysis05/residual_views.log`：首个诊断调用使用相对路径，而生产 wrapper 切换 worktree cwd，未读到脚本。改用绝对路径的第二次调用保存在 residual_views_attempt02.log；没有产品重跑或证据覆盖。
- `documentation_binding_correction.json`：曾在第一版冻结检查后向已冻结的决策文档追加下一版说明；发现后原字节恢复并核对原 SHA，新说明另写 REPAIR_DECISION03.md，第二版重新冻结。没有更改受测实现/计分记录；该短暂文档漂移仍如实披露。
- 经验对应控制：细条 unknown 抽样行为测试；正确完整赢家的上界剪枝测试（含乐观首名被真实遮挡）；实际几何 full-mask⊆upper-bound 控制；边界记录 measured seed+coarse/fine进度。它们预防本次已证实缺陷，不证明整个进场目标已可满足。
- 安装态命令复算的 `installed03_reproduction` 首调用启用 ROS launch 自动发现，提前导入未在目标集合的相邻测试而 collection失败（exit4）；`installed03_reproduction02` 关闭自动插件和源码 conftest 后仍漏了 perception 测试 fixture目录（一个collection error）。第三调用显式加入该测试目录，358 ID全等通过，检查产品模块不从源码导入。三份调用脚本、环境、输出均保留，断言与ID期望没有修改。这是复算工具修复，不是删除失败样本后聚合产品为通过。
- Q2 新任务ID曾由旧通知脚本分配但未写追加 ledger；已仅在 mailbox 锁内补登同一已存在ID，记录于 coordination_ledger_repair.json，不创建/伪造任何独立 Claim 或放行。
