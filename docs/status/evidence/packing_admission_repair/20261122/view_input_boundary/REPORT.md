# 启动视点异常输入：反例、修复与离线验证

本代工程判定：pass（仅离线输入边界）。产品提交7a69f281b99a4ae47161279b6995948ad18b57eb。原八小时截止2026-11-22T07:55:05+08:00不变；总goal、实际观测收益、当前完整周期与容量仍未完成。

## 已观察到的问题与因果链

经实际OperationSimDriver.observe_pose入口、真实CameraInfo和完整产品快照fixture，分别输入D=[NaN]、[+Inf]、[-Inf]。修复前3/3都产生1个IK请求和1个action请求且未抛输入错误；修复后3/3具名STARTUP_VIEW_INVALID_INTRINSICS且两类请求均为0。IK和action是离线替身，未发ROS服务/动作，不是实机危险运动记录。原测试程序、输入构造、失败日志、退出码与对应源字节身份保存于commands/before_camera_boundary及program_objects。

源码机制：有效但不支持的有限畸变应抛UnsupportedPrediction，selector捕获后保留原基线。原实现先判断D!=0，没有先判断有限性，非有限D也走相同异常类型。缺陷是把损坏输入归类成兼容回退，不是需要更大规划预算。修复在StartupViewInputs拥有者校验有限性，保留有效但不支持的兼容策略。没有修改排序、安全参数或观测动作。

这证明新视点输入的异常边界有缺陷并已修复；不证明历史g8/g11故障曾包含非有限畸变。原历史输入K/D相同且有限的记录保持不变。

## 验证与对照

| 工件 | 实际结果 | 证明范围 |
|---|---|---|
| before_camera_boundary | exit1，3 failed | 修复前损坏D可越过实际driver输入边界 |
| after_camera_boundary | exit0，9 passed | 3种非有限D的driver拒绝、3项直接异常分类、空/全零D支持、有限非零D基线回退 |
| focused_source / focused_installed | 各174 passed | 相同9模块测试在源码和纯安装环境均通过；174个不同控制，不是348个 |
| production_build | exit0，15包，concurrent_changes=[] | 受影响产品构建成功；收据保留原有无关dirty状态 |
| check_install | exit0，291/291 | 官方声明安装项全部匹配、当前Python语法检查通过 |
| installed_archived_fixture | 仅1次，0.542173s，剩余9.457827s | 有效归档输入的目标、关节hint、823键、完整预测detail与第8代安装结果逐字段相等 |
| finalize_boundary02 | exit0 | 同时核对上述预期、6个实际安装模块字节及原始输入SHA |
| verify_ancestors | exit0，8个封存目录 | 原输入/诊断/失败记录未被本代改写 |

归档fixture仍选half_plus_center_aim。先前完整原生守卫端点的身份证明保存在view_intent_implementation/guarded_endpoint_reuse.json，本代只按SHA复用；新原生服务调用数0。该结果不是新的路径认证、实测信息增益或装箱成功。真实场景中IK可能选不同物理枝，仍必须通过原生IK和已有全臂守卫。

finalize_boundary初次exit1是本代审计脚本仅识别“.”而漏识别pytest失败前缀“F”；未重跑反例或归档fixture，改为严格匹配两种进度前缀的完整JSON行后finalize_boundary02通过。初次脚本、stderr和返回码全部保留，不能将其算成产品失败或抹掉。

## 维护与二阶影响

新增校验仅收紧损坏输入的错误分类：有限非零D仍回退，空/全零D仍运行原有预测；候选数、10s共享预算、单原生IK、既有守卫和显式重试规则均不变。错误输入不再消耗下游规划预算，运维得到具名输入故障而非规划超时。没有新模块、缓存、IDL或源优先级。近旁README、驱动行为控制及项目回归skill记录“合法不支持≠损坏”，防止后续可选模型吞掉输入错误。

范围仍是新自适应视点链的输入准入。本次没有声称对所有旧驱动/传感器接口做全局畸变验证。

## 资源与尚未完成

新原生采集/准入扫描/Gazebo/物理动作/计分均0；归档selector仅1次、本地refine最多4次；同时独立任务不超过2。各命令elapsed/RSS和完整argv在commands.jsonl，largest child RSS为构建命令371768KiB；没有独立连续采样聚合RSS，不以单进程最大值冒充系统峰值。证据约8MiB，最终准确值见manifest_index。所有失败原样保留。

8个近地occupied格仍缺独立实机地板/空场/标定误差证据，不能归为2cm物体或清除。实际视点覆盖、prepare与connection、完整单箱/original3和混合容量均未在本代执行。g10 connection预算/g11直连仍缺live验证。仅有离线预测和单次耗时不能替代这些结论。

## 可复现入口

精确命令见commands.jsonl及各commands/*/result.json；冻结测试清单test_paths.json。生产环境为scripts/production/run.sh。source_test_command.json保留源码模式完整参数；安装模式只将两个test目录加入pythonpath并设置G_INGRESS_TEST_MODE=installed。archived_fixture.py --installed --output NEW_JSON使用归档传输替身并核对11次读/1次release；本代额度已用，不因脚本可运行就授权重复。

summary.json为机器判定，seal_evidence.py --verify为只读完整性校验；源/安装字节由build收据、install_check及fixture模块SHA共同绑定。原始历史CDR及所有祖先文件均未复制成新观测或回写旧判定。
