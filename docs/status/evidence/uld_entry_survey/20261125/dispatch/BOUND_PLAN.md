# 进场验证 g1：具体资产与阶段派发

本文件将 `../entry_validation_plan/PLAN.md` 的指标绑定到具体运行资产。
父任务 `ULD-ENTRY-20261125`，子任务 `ENTRY-VALIDATION`，generation1；owner
`test/claude/glm-5.3`。完整步骤见 `CLAUDE_EXECUTION.md`。

受测产品固定 `27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4`，路径
`/home/adamliao/.cache/elfin-entry-survey-20261125`。构建回执
`../engineering/build01/manifest.json`（15包）；安装态工程回归351项通过，
补资产后安装检查300项通过。源树不继承主工作区dirty或未跟踪native-cycle测试。

运行资产：本目录 input_profile.yaml、recovery_simulation.json（仅将旧配置
max_container_view_jobs从2改为0）、asset_receipt.json（用户已授权的4链接137文件）；
survey配置是受测工作树 scripts/production/config/entry_survey_v1.json；
semantic deps `/home/adamliao/.cache/elfin-semantic/20261112-operation-g1`。
profile取受测install字节；实际传感器由两条运行命令显式覆盖为rgbd_lidar。
未修改产品实现或构建后源文件。固定ROS domain7，无GUI/RViz，observer，20mm格。

派发分阶段：

| 阶段 | 现在可运行 | 放行/验收 |
|---|---|---|
| E0只读冻结、安装、资产核对 | 是 | bundle/protected哈希一致、源clean、install300/300、assets4/137；资源门通过 |
| E1 fresh非运动预演 | E0通过后 | STARTUP_READY、zero scored、capture全、零残留；900s协调器wall+90s清理；所有尝试保留 |
| E2 单次不计产品分的进场survey | 否，等待E1与独立reviews放行文件 | verify_dispatch --live exit0；一次600s、≤4视角、返回；全active U=0；零产品调用 |
| E3归档与独立核验 | E2尝试后 | 完整重算coverage/增益/时间；捕获和身份末门；分列五项判定 |

`dispatch_ready=yes`只表示上述整个有条件任务可认领，绝非已取得运动许可。
Claude不得创建或修改放行文件。若E0/E1过而release未到，可回帖blocked并等待同代
继续；不能将缺许可记成产品失败，也不能将预演通过记成进场成功。
独立reviews只可在核验本bundle、E0与实际新鲜rehearsal后签发scope
`one-unscored-entry-survey`。release字段由verify_dispatch.py直接限定：
authority_role/revision/bundleSHA/scope/独立性、禁止evaluator自发放行、
实际rehearsal summary/identity/成功attempt manifest SHA。旧代release/T1/T2无效。

冻结生产者 build_dispatch.py 输出命令数组、protected清单与FREEZE。
运行输入与判官一并保护；评测输出目录固定 `../claude_entry_eval`。
此目录不得包含预先伪造的survey或预演结果；门控制使用gate_controls01中的
显式synthetic fixtures，完全不属于生产证据。

样本：一次survey、零产品箱；无重跑择优、无多次AND可靠性门。
资源：单case64GiB、全任务128GiB；启动前磁盘84GiB（64+20保留）、
MemAvailable20GiB。外层driver1200s，survey内部600s不变，最后120s保留给返回和
最终采集。每视角120s与现有更短调用上限同时生效。等待仿真槽位单列。
E0/E1异常只读记录，回工程；不自行修实现、重建、改配置或改哈希。

详细指标/证据/缺样本规则按指标计划。最终task_execution / entry_coverage /
guarded_motion / capture / product五列；产品一律not_evaluated。
E2没有发射时，coverage/motion等未测列不得填PASS。若E2成功，下一步仍需另案
合法carry见证，再冻单箱；本线程不自动扩到装箱或容量。
