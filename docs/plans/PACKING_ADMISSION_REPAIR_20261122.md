# 当前装箱准入瓶颈：八小时工程定位与修复

用户目标：完成当前总目标的第1项（定位准入瓶颈）和第2项（实施有证据的必要优化）；8h墙钟内推进，记录问题和优化方案。实机可用信息为唯一决策输入，代码可维护。方向不明确则先完成根因定位，不猜测放宽安全语义。基线847516f7；正式派发使用其完整SHA和本计划提交SHA。

Owner eng/codex/gpt-6，parent PACKING-SEARCH-20261119，subtask ADMISSION-ROOT-REPAIR，generation1，depends_on none。用户本轮授权工程实现及离线验证；这不是对历史补证预算的追认。旧调查原判及全部证据保持独立。

## 工作范围与顺序

1. 冻结当前dirty状态/相关源字节及归档输入身份。复用G11传感器快照、实际attachment和实测hull；不调用sim GT/spawner/mesh/未来箱序。先运行现有同消费者正负控；保存实际程序、argv、stdout/stderr/exit、版本和资源。
2. 沿实际占据更新→原生surface→floor-relative适配→支撑/体积/释放包络准入，提供可重放离线入口。独立控制精确地板回波、最低层内部命中、真实抬高障碍、unknown/occupied体积、错误身份/缺变换/重复旋转/释放落稳混淆。比较竞争解释，不能将voxel顶面当实际测量高度。
3. 从归档采集已有raw point/depth与TF可恢复性开始追肇事格；仅可报告快照机制或兼容命中时如实标示，不杜撰原历史归因。原生受控反例可证明实现缺陷，但不自动证明历史唯一根因。
4. 核对枚举→frontier→续搜的集合单位和实际调用链，优先找最小可运行反例；若证实当前接口丢候选或错误终止，修其拥有者，不叠加第二套枚举器。
5. 按已证实缺陷实施修复及附近行为测试/文档。占据、unknown、安全间隙、支撑比、release gap不得凭统计放宽；新的物理证据政策必须写清来源和失效语义。若测量不足，则交付准确根因边界与实机可实现的补采入口，而不是制造产品成功。

## 判定与验收

- 方法：同一实际CLI入口合法fixture accepted=True；墙外/unknown/occupied分别按预期规则拒绝；身份和相位损坏具名拒绝或not_evaluated，失败退出非零。每独立控制一次，无概率/可靠性推断。
- 原生转换：受控传感器命中经原生产C++更新和surface路径；独立预期与实际voxel/top/消费者判定相符。控制不能复制生产公式冒充原生调用。记录实际执行层。
- 精确域重放若必要：完整geometry/pose/map身份，无粗舍入；独立expected键集合对比actual结果，输出逐键结果或可无损还原的编码。只补当前决策必需部分，不恢复不可追溯历史为“当时已验证”。旧384条结果可复用，必要时正式复放一次。
- 产品改动：修复前反例失败、修复后通过；原安全负控均拒绝，map/geometry身份边界无回退。相关已有测试0 fail/error；未涉及领域不要求全库测试。
- 构建/安装：涉及产品包按production build说明构建，install/source字节一致且Python可编译；保留build receipt与受影响包测试结果。只需完成本次离线工程验证，不宣称live/原三箱通过。
- 交付：REPORT.md、机器summary/原因及方案账本、命令日志、输入/代码/产物SHA、反例完整中间输入和失败日志；代码提交仅本任务改动。逐项记录direct/source-established/hypothesis及残余风险。

## 资源与停止

新工程预算独立从claim起8h，最多2500000准入调用（含失败、控制和重跑），最多256个原生受控acquisition（归档逐点溯源不等于向地图写入），2 CPU worker，总RSS8GiB，新增证据8GiB，磁盘余量20GiB；阶段20min内至少写进展或checkpoint。没有全域重复扫描义务。缺原始输入时标unknown并继续独立实现/反例，预算耗尽保留进度；不把partial标complete。

不启动Gazebo/ROS动作/评分或物理运动；若以后需要新live，单独冻结验收。用户已授权修改产品，不沿用旧只读任务禁止源代码修改约束。不得改旧受测hash认证新实现。

## 具体入口与dump

初查：scripts/production/run.sh /usr/bin/python3 -m pytest -q src/luggage_planning/test/test_admission_replay.py；原生构建/运行用src/uld_occ_observer/CMakeLists.txt已定义的core/test targets，并在实际新CLI确定后保存argv。

证据根docs/status/evidence/packing_admission_repair/20261122/engineering/。每次失败保留输入、predicate detail、原生voxel/surface数据、stdout/stderr及代码SHA，独立attempt目录；静态离线无sensor时间窗要求。已存在产品/历史证据不可覆盖。实现与测试使用同一精确源码版本；当前有他人dirty，逐文件保护并显式stage本任务路径。
