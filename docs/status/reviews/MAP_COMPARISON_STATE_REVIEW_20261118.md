# Detector 状态检查、属性分类与地图比较命名复核

本轮按用户决定保留文件和模块结构，只澄清两种地图比较的命名、注释及 README。
基线为 `5282f166d204a3f2ef3adc1d4ec0da32651519bc`；计划提交为
`68dba9afbfcd3202599dd244141606da4707b0b3`。工作区已有其他任务的未提交修改，未纳入本轮提交。

## 状态检查到底有多少，是否属于防御性编程

对当前 [LuggageDetector 源码](../../../src/luggage_perception/scripts/luggage_detector_node.py)
作 AST 盘点：67 个直接方法、93 个被直接赋值的 `self` 属性名、183 条 `if` 语句、
16 个条件表达式。后两项是语法数量，不是状态机状态数，也不是有效性检查数量。
本轮没有对每条分支作语义归类，不能据此认定所有检查必要或冗余。

代表性的源码机制如下：

| 位置 | 实际行为 | 性质 |
|---|---|---|
| `_cloud_cb`（875 行） | 先在锁内保存最新点云、时间和 frame，再检查时间键、语义配对和提交条件 | 原始缓存更新与检测准入分开；并非所有更新都由有效性检查挡在前面 |
| `_maybe_emit_joined`（898 行） | 等待同次采集的支撑深度，已有则提交；缺少则暂存并有超时处理 | 异步输入对齐与排队策略 |
| `_on_current_box`（1361 行） | 身份变化撤销吸附上下文；代次变化清理授权读取；清理配对和帧窗口，按策略保留静态平台支撑历史 | 生命周期切换，各类数据有不同的失效规则 |
| `_current_directed_suction_context`（1402 行） | 上下文的箱号或 generation 与当前箱不符时返回空 | 身份契约，防止跨箱使用证据 |
| `_instance_gate_reason`（1444 行） | 检查当前箱、过滤统计代次、点数 | 检测准入与输入有效性 |
| `_frame_to_detect`（2314 行） | 先记录年龄诊断，再按年龄、代次、PCA、稳定性等拒绝帧 | 新鲜度及测量质量准入；失败仍更新诊断 |
| `joint_operation/execution.py::_matches`、`validation_finished`（72、92 行） | 当前执行状态与 pending token 必须匹配；过期回调不推进执行 | 明确的执行状态机和异步回调约束 |
| `OperationMapSource.__post_init__` | 校验类型、范围、摘要、时钟等 | 边界输入校验，属于有明确契约的防御性编程 |

因此不能把它理解为“一堆 if/else 决定状态是否更新”。至少包含缓存、证据准入、
异步对齐、执行转移和诊断五种不同职责。状态机在已有状态、事件、转移约束的情况下
使用条件判断很自然；把它改成状态表也不会消除这些业务规则。

防御性编程不是缺陷类别。应保留边界校验和过期回调检查；需要反对的是无依据的重复校验、
隐藏错误的默认成功和已经失去前提的兼容分支。本轮未证明哪些检查属于这些问题，
不据分支数量删除它们，也不宣称已排除竞态。

Hardcoding 要看策略值是否固化且难以追溯，不由 `if` 的写法决定。例如源码中的
`_raw_buffer_maxlen = 15`（541 行）、`normal_tol_deg = 20.0`（567 行）、
`create_timer(0.005, ...)`（771 行）是写在代码里的策略数值；其中有的带有历史理由。
是否应参数化取决于谁需要调整、是否需要独立部署、是否有测量依据，不能仅因字面常量就判为错误。
本轮不修改这些数值。

## 93 个属性：8 个用途类别

按主要用途人工归类，每个名字只归一类。完整成员、首次赋值行、赋值方法和源码 SHA-256
见 [机器可读清单](../evidence/map_comparison_state_review/20261118/detector_attributes.json)。
这些类别用于理解现状，不代表建议拆成 8 个模块。

| 类别 | 数量 | 例子与解释 |
|---|---:|---|
| 配置与策略参数 | 22 | `_cloud_max_age`、`_estimate_retry_count`、`_component_config`；含标量和配置对象 |
| 算法与业务服务组件 | 9 | `_pipeline`、`_geometry_gate`、`_join`、`_directed_suction_service`；保存组件实例引用 |
| 采集、对齐队列与缓存数据 | 15 | `_raw_buffer`、`_pending_joins`、`_rgb_by_stamp`；有独立行为的 `_frame_window` 按组件归上一类 |
| 当前身份、观测状态与授权关联 | 9 | `_box_id`、`_box_generation`、`_status`、`_auth_reads` |
| ROS 与 TF 句柄 | 11 | 7 个 publisher、2 个 ROS service handle、TF buffer 和 listener |
| 线程与同步 | 9 | 7 把锁、callback group、估计线程 |
| 诊断计数、失败信息与证据采集 | 15 | `_last_failure_reason`、`_timing`、各类 capture 对象 |
| 内存维护 | 3 | `_gc_on_epoch`、`_gc_post_epoch_deadline`、`_scratch_buffers` |
| 合计 | 93 | 不是 93 个状态，也不意味着 93 个属性同时存在 |

此前用“配置和 clients”概括不准确：本类直接 `create_client` 调用数是 **0**。
这里统计的是 ROS server/publisher/TF 句柄及算法组件；没有审计每个组件内部是否创建 client，
所以不能外推整个依赖树没有 client。

“属性、对象、模块”是不同概念：属性是这个类持有的名字；其值可以是配置值、
数据容器或一个组件对象；组件的实现才位于某个 Python 模块。
配置既有 ROS 参数，也有 `ComponentConfig`、`DynamicTopConfig` 等配置对象，
并非全部属于一个独立配置模块。也不存在“一项属性就是一个模块”的关系。

93 的统计口径为类内直接 `self.x = ...` 等写入，不包含容器项更新、嵌套对象变更或动态
`setattr`；仅在构造函数赋值也不代表该对象不可变。规模说明理解成本，但单凭规模
不足以证明必须拆分。按用户决定维持现状；未来若有实证需要拆分，应围绕不同的生命周期、
锁所有权、输入输出和失败处理边界，而不是按行数切文件。

## 本轮命名与注释调整

| 原接口 | 新接口 | 契约 |
|---|---|---|
| `source.same_planning_content` | `source.same_planning_source_identity` | 比较 `OperationMapSource` 的明确来源字段，包括 map revision 与 content digest；忽略 observed revision、integration stamp |
| `snapshot.same_planning_content` | `snapshot.same_native_collision_content` | 比较 native volume 和 surface 中用于碰撞及支撑的内容；不比较 provenance、revision、时间 |

二者都不刷新证据年龄，也不独立授予执行权限。log-odds 更新可以改变 map revision、
但保持 native 分类不变，因此前者可能为假而后者为真。调用方仍需独立检查来源和新鲜度；
native 内容改变时需要重新认证。

12 个 Python 文件中的定义、导入、调用和对应测试已迁移。最近的
[mapping README](../../../src/luggage_mapping/README.md) 增加对照表、遗漏项和使用边界；
[文档总入口](../../README.md) 链接该契约。保留历史 JSON 证据中的两个
`same_planning_content` 键，避免顺带改变归档格式；它们不是旧 API 调用。
本轮没有修改 wire/IDL、检测策略、执行状态机、模块结构或安装产物。

明确命名与就近注释足以解决本例的同名歧义，成本低且可以验证。
它们不能自动解决多个对象必须原子更新、生命周期相互冲突或多个模块争夺状态所有权的问题；
那些需要先证明具体问题，再决定是否调整结构。本轮不把这些潜在问题当成已发现缺陷。

## 验证与限制

测试运行器及原始输入、日志、JUnit、夹具修复记录保存在
[统一 evidence 目录](../evidence/map_comparison_state_review/20261118/)。
`raw_test_output.tar.gz` 保留原始日志与 JUnit 字节；可读副本仅去除行尾空格，
各阶段中间案例分别保存在 `cases.tar.gz`，均有 SHA-256 回执。

1. 初次改名前运行：259 项中 257 通过、2 失败。失败是既有测试用 `object.__new__`
   绕过构造函数，却缺少 `static_environment` 字段。保存失败日志与中间数据后，仅在测试夹具中
   补入构造函数默认值 `False`；未修改运行实现以迎合测试。
2. 在该夹具修复后的基线及改名后各运行一次相同离线测试：均 **259 通过、0 失败、0 跳过**，
   用例身份和结果逐项一致。各有 1 个既有 JUnit `record_property` 兼容性警告。
3. 对 12 个 Python 文件反向替换获准的新标识符、移除 docstring 后，AST 与归档原文件一致；
   夹具另行证明只有一条默认值赋值；detector 的源码哈希未变。
4. 当前 `src/` 与 `scripts/` Python 源码中不再有旧函数的定义、导入、名称或属性调用；
   仅保留上述两个 JSON 键。README 本地链接核对通过。
5. native-owner 测试仅迁移导入和调用，没有执行。未启动模拟器、原生 owner 进程或机械臂，
   不能将此离线结果等同于全流程或安装包验收。

复查命令：

```bash
python3 docs/status/evidence/map_comparison_state_review/20261118/verify.py
bash scripts/check_agent_contract.sh
git diff --cached --check
```

离线测试的实际命令为 `scripts/production/run.sh /usr/bin/python3
docs/status/evidence/map_comparison_state_review/20261118/run_tests.py <phase>`，
phase 为 `before`、`baseline`、`after`，每次结果目录拒绝覆盖；运行器、source import 路径与
完整 pytest 参数见各阶段 `receipt.json`。复现时使用新的证据目录，不能覆盖原始失败数据。
