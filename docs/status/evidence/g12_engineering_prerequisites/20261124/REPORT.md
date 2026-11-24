# G12 E0 工程前置收口

E0 完成。受测产品提交 `cc41a2e88b57df3c249675f1e37a5ed5c52d97d6`；
T1/T2 可由 Claude 独立只读执行，T3 尚未授权。没有 Gazebo 或计分运行，
不改变任何历史判定，不宣称 P1 live、original3 或容量已经通过。

## 修改与身份

- `0d4a4b87`：接管并提交 initial_empty 边界；允许它作为绝对地板高度的
  free，拒绝 occupied、非地板 free、不明来源。保留来源，不伪造成 sensor。
  同时在恢复运动前后保存 need/ROI、共享 deadline、预约动作和终态，包含守卫拒绝。
- `cc41a2e8`：修复旧测试对碰撞对象数量的依赖。相邻 unknown/occupied 体素
  可以合并，测试改为检查两格均被覆盖、几何外边界及精确垂直高度。
- 受测目录 `/home/adamliao/.cache/elfin-g12-e0` 是干净提交快照；构建清单的
  2,195 个源文件逐字节等于提交。两份 COLCON_IGNORE 是明确记录的构建发现边界。
  原工作区仍有其他人的改动，不冒称全工作树干净，也不使用其旧安装前缀。
- 未跟踪的 native-cycle 文件原地保留，SHA-256
  `0b85819b706309a2800fd18e8bdcfc0f80f1a3cfbcdc2481b84334f9839e6b66`；
  独立源树及本代候选测试集均不包含它。见 `source_isolation.json`。

## 验证

| 范围 | 最终结果 | 工件 |
|---|---|---|
| 生产构建 | 15 包 exit 0，concurrent_changes=[] | build02/manifest.json |
| 安装 | 291/291，failures=[] | install02.json |
| 原回归 | 精确455 ID，全通过，零缺失/新增/重复/fail/error/skip | regression02/summary.json |
| 新增及所有者消费者 | 34 独立用例通过，产品模块全部来自独立 install | owner_tests03.xml、owner_imports03.json |
| 新编译原生 CTest | 13/13 | native_ctest02.xml |
| 真原生 owner / Python reader | 39 主 RPC +4 release 请求/响应；身份负控、幂等冲突、双向初始化互斥、真锁/拒写/重启通过 | native_services04/ |
| 新放行门真实 CLI | 6 正反控制通过；无 live child | gate_controls01/ |
| 冻结复核 | 6,897 保护文件、外部语义依赖回执及其14,666文件验证通过 | FREEZE.json、freeze_verify01.log |

全部可执行命令见 `dispatch_bundle.json.commands`；脚本、精确输入、XML、RPC
请求/响应、配置和失败中间产物均保留。本表按最终适用用例计数，不将重复工程
探针累加成成功率。较早探针的 RPC 数分列在各目录 summary，不将未录制的辅助
调用补写为精确总数。

保留两次工程失败：旧测试一次 17 pass/1 fail；一次 CTest 在原生构建未完成时
提前启动，4 项失败/未运行。分别保留 `owner_tests.xml`、`native_ctest.xml`。
最终修复与顺序验证如上；没有改原生算法、几何余量、支撑/释放/unknown 政策。

## 输入与冻结

完整 `recovery_simulation.json` 保留原有仿真工作负载的 sampling、关联策略、
样本形状及 IK 种子设置；来源及 SHA 在 `recovery_provenance.json`。
本代 jobs2、总额外动作4，共享1,200秒。该预算是从既有600秒仿真实验额度按
两个任务扩展的资源分配，不是测得的生产 SLA；原工作负载也未通过完整装箱验收。
关联参数仅为仿真 conformance 设置，不称真机标定。

原 carryon profile 保留，新增可配置的 spawner seed=0，使质量随机采样可重放；
该显式输入差异记录在 `input_manifest.json`。不向在线规划暴露箱序/真值。

已产出 `dispatch_bundle.json`、`protected.sha256`、`evaluator_contract.json`、
`control.json`、`FREEZE.json`、36组 `mechanism_matrix.json` 及所有新增探针。
冻结生产者拒绝覆盖现有冻结；评测者不得修改受测源或自改哈希。

T3 完整命令已给出，但入口强制检查独立 reviews 放行、精确 T1 集合、36组
T2 结果、fresh rehearsal 和资源余量。当前没有 reviews_live_release.json，
真实负控返回 INDEPENDENT_LIVE_RELEASE_MISSING，不启动仿真。
主进程通过 exec 接续既有 campaign owner，保持单一取消所有权。

## 共因与预防

| 原问题 | 可证明的机制 | 本次预防 |
|---|---|---|
| 工作树/安装一致但提交不同 | 构建曾包含未提交文件 | 干净提交快照构建；冻结生产者逐文件核对 Git 提交字节 |
| 未跟踪测试被当成本代证据 | 构建发现范围不等于正式用例范围 | 保留原文件、隔离源码；原455/新增34/原生13身份分列 |
| 合并后旧测试报错 | 断言内部对象划分，未断言空间语义 | 同一测试验证占据并集及高度 |
| 守卫拒绝缺恢复谱系 | 原记录只发生在成功观察之后 | 运动前写need，异常也写终态；成功/拒绝控制 |
| 自改源再自冻结 | 实现、取证与放行责任未分离 | 工程提供不可覆盖冻结；评测只读；live 独立放行门 |

这些规则已落在生产者、边界记录、行为测试与执行合同中，本次无需再建一个
重复 skill。后续 Claude 必须独立报告36组实际覆盖，不能由本表代替 T2。
缺少某变体就记 not_evaluated，返回工程，不发新 live。

## 未评估

P1 实际信息增益/运动、单箱全周期、original3、混合箱序及容量均未评估。
实际部署 P2/P3 仍缺权威结构几何和进场核验来源，本代只测合成接线。
每条命令、资源限额、产物和后续解锁规则见 `CONTRACT.md`。
