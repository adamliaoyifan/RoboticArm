# 新工程师接手认知成本审计

审计日期：2026-11-18。基线：`ccff859c7501d203b9fa9aff43855de916d5b081` 加
[原有工作区修改清单](../evidence/project_comprehension/20261118/baseline.json)。
范围：当前源码的命名、抽象、职责与导航；没有修改运行策略，没有启动仿真或实机。
本报告是优化建议，不是已批准的运行重构或全流程验收结论。

## 1. 判断与接手成本

**项目可接手，但接手者需要付出的成本显著高于业务本身要求。主要障碍是必须自己还原当前路线、配置和状态所有权，并裁决互相矛盾的局部说明。**
不能简单归因于“文件太长”或“抽象太多”：一部分长文件是兼容工具，一部分高依赖节点是正常装配入口；地图证据、运动权限、抓取几何的分离有明确目的。真正应减少的是跨文件猜测、隐式宿主协议以及旧说明对当前实现的误导。

假设工程师熟悉 Python/C++、ROS2、机器人运动规划，环境可构建且已有可用证据：

| 接手能力 | 当前估计投入 | 主要成本 |
|---|---|---|
| 分清目录、当前入口、兼容/研究/验收工具 | 0.5–1 个工作日 | 默认路线和安装前缀不能只看一个 README |
| 解释一次观测→准备→执行→放后观测的主链 | 累计 1–2 个工作日 | 地图身份、坐标、私有场景、执行授权需要串起来 |
| 独立提交一个边界清楚的小修复并给出可信证据 | 累计 3–5 个工作日 | 要辨认实际消费者、源代码与安装产物、离线门禁与运行证明 |
| 独立定位主链跨模块问题、承担回归 | 约 2–4 周 | 感知与执行状态、多种失败/撤销/重启路径、证据生命周期 |
| 掌握所有工具、研究路线及实机现场 | 不能仅凭源码给可靠工期 | 现场依赖、设备、标定与历史运行知识未做交接试验 |

这些是工程估计，**不是计时实验，也不是承诺工期**。不熟悉 ROS/机器人者的领域学习成本另计。
“整个项目”不应等价于逐行读完所有代码；合理目标是能识别主路线、找到权威契约、知道每种状态由谁写入，并能用证据定位失败边界。

## 2. 实际覆盖与测量边界

扫描 `src/*/package.xml` 的 14 个包，原始清单 1,523 个代码/接口文件；再人工检查启动、生产构建脚本、架构入口和实机部署说明。
实机目录单独有 ROS2 executor 与 Docker/Noetic executor，未混入主工作区统计。

| 分类 | 文件数 | 解读 |
|---|---:|---|
| 工作区自有 runtime Python | 604 | 包含仍保留的评测/调试工具，不等于生产可达文件数 |
| 工作区自有 runtime C/C++ 及头文件 | 69 | 已排除生成的 IKFast 文件 |
| launch Python | 23 | 入口装配；不能与纯算法模块用同一依赖数标准评价 |
| Python 测试 | 639 | 文件数不是用例数或通过数 |
| C++ 测试及头文件 | 28 | 未在本轮执行产品测试 |
| msg/srv/action | 134 | 包含 observer 自有接口，不仅是 luggage_msgs |
| 外部依赖 pymoveit2 | 25 | 单列，不作为自有架构重构优先对象 |
| 自动生成 IKFast C++ | 1 | 13,596 行；不能作为最大“坏文件” |

自有 runtime 代码合计 168,782 行，含注释和空行；**不是必须阅读量**。
Python AST 解析失败 0；识别出 1,695 条静态内部 import 边。这包含条件/兼容导入，遗漏动态加载，不能证明实际运行路径。
例如 `prepare_node.py` 的静态递归导入范围是 195 文件/46,184 行，`motion_planner_node.py` 为 218/54,847；这说明“顺着每个 import 阅读”不可取，不说明每次执行都会用到这些文件。

[原始清单](../evidence/project_comprehension/20261118/inventory.json)、
[修正分类与统计](../evidence/project_comprehension/20261118/analysis.json)、
[机器可读问题](../evidence/project_comprehension/20261118/findings.json)、
[源码归档清单](../evidence/project_comprehension/20261118/source_manifest.json) 可交叉核对。
归档保存 1,548 个输入的实际字节，包括扫描源码、manifest 及选定人工检查文件；因此原有 dirty 输入不会被悄悄解释成干净基线。
原始 collector 的排除说明过宽：目录过滤没有排掉上述生成 IK 和独立的 pymoveit2 包，已在派生统计明确纠正，未覆写原始结果。

目录的第一层职责可先按以下范围识别，再进入架构索引；这是阅读导航，不是新增 owner 契约：

| 包/目录 | 初次接手时的理解范围 |
|---|---|
| luggage_perception | 实测输入、预处理、检测/几何/抓取信息与证据 |
| uld_occ_observer、luggage_mapping | O 后端实现，以及 O/G 共用的只读地图证据边界 |
| luggage_packing、luggage_planning | 放置提议与约束；准备、认证、执行授权和状态机 |
| luggage_description、luggage_msgs | 场景/物理几何权威与配置；跨节点 wire 契约 |
| luggage_gazebo | 仿真装配、测试输入、评测 driver；不是另一套生产业务权限 |
| elfin_description、elfin_control、elfin_moveit_config、elfin_mvp_bringup | 机器人描述、控制/MoveIt 配置与基础 bringup；配置型包即使代码计数为零也有作用 |
| joint_command_capture、pymoveit2 | 采集工具，以及独立外部依赖边界 |
| deployment_ws | 现场 executor、设备和主机约束；不与 Gazebo 入口混用 |

## 3. 新工程师首先需要掌握的主线

下面是源码建立的职责关系示意，不是本轮运行轨迹；兼容服务和研究路线另列，不要求先读完。

```mermaid
flowchart TD
    A[启动 profile / CLI / 活动场景] --> B[解析配置与运行清单]
    B --> C[实测感知：箱体与抓取信息]
    B --> D[单一地图 owner：O 或 G]
    C --> E[完整操作准备]
    D --> F[只读 map snapshot / provenance]
    F --> E
    E --> H[共享 placement_query 提议与几何准入]
    H --> I[原生路线搜索 / 完整操作认证]
    I --> J[保留的完整操作计划]
    J --> K[执行时新鲜度 / 原生再认证]
    K --> L[唯一运动 owner / 状态机 / journal]
    L --> M[运动、吸附释放、真实放后观测]
    M --> D
```

具体阅读顺序：

1. [项目上下文](../../CONTEXT.md)、[架构索引](../../architecture/README.md)、[生产编排契约](../../architecture/production_orchestration.md)：先理解授权和 owner。
2. [当前 simulation profile](../../../src/luggage_gazebo/config/joint_operation.profile.yaml)、[launch](../../../src/luggage_gazebo/launch/sim_world.launch.py)、[operation_composition](../../../src/luggage_gazebo/luggage_gazebo/operation_launch.py)：确认实际路线及覆盖关系。
3. [prepare_node](../../../src/luggage_planning/luggage_planning/joint_operation/prepare_node.py)、[preparation](../../../src/luggage_planning/luggage_planning/joint_operation/preparation.py)、[placement_query](../../../src/luggage_packing/luggage_packing/placement_query.py)：看装配、业务准备及提议边界。
4. [map source](../../../src/luggage_mapping/luggage_mapping/source.py)、[map snapshot](../../../src/luggage_mapping/luggage_mapping/snapshot.py)、[抓取几何](../../../src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py)：理解不可混淆的身份和坐标。
5. [执行状态机](../../../src/luggage_planning/luggage_planning/joint_operation/execution.py)、[runtime](../../../src/luggage_planning/luggage_planning/joint_operation/runtime.py)、[runtime ports](../../../src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py)：看权限、状态和真实副作用。
6. 修改前再读 [production runner](../../../scripts/production/run.sh)、[builder](../../../scripts/production/build.py)，并区分源码、受测归档和实际安装产物。实机工作再进入 [deployment_ws](../../../deployment_ws/README.md)。

重要分流：当前完整操作的 placement 经 `prepare_node._placements` → `placement_prior.requests.enumerate_placements` → `luggage_packing.placement_query`；不能因为名字叫 `placement_planner_node` 就假定全部生产请求都经过它。`legacy_segments`、独立 placement 服务、评测 driver 和实机 CPS 通道也不能混成一条链。

## 4. 十项具体问题与优化方向

优先级指建议实施次序，不是已发生事故的严重度。逐项源码行号、hash、保留约束和建议验证程序见 `findings.json`；下文给出理解成本的机制。

| ID / 优先级 | 具体位置与问题 | 接手者额外承担的推理 | 优化方向 |
|---|---|---|---|
| C01 / P0 | [planning README:166](../../../src/luggage_planning/README.md#selecting-the-route) 说裸启动默认 legacy；[launch:1388](../../../src/luggage_gazebo/launch/sim_world.launch.py) 默认载入 joint_operation profile | 区分 fallback 默认与真正生效默认，还要裁决文档可信度 | 当前/兼容/评测入口表；默认说明绑定解析后的 profile |
| C02 / P0 | [placement node:527](../../../src/luggage_packing/scripts/placement_planner_node.py) 注释仍称 oracle 尺寸字段存 ceiling；[scene getter:270](../../../src/luggage_description/luggage_description/scene_tf_config_utils.py) 历史名称也有误导 | 同时阅读 AGENTS、oracle、场景 helper 才敢使用高度 | 修正近端注释；新消费者只用已有明确 getter；保留归档兼容 |
| C03 / P1 | [LuggageDetector:337](../../../src/luggage_perception/scripts/luggage_detector_node.py) 2,753 行文件，类 67 方法、93 个 self 写入属性 | 读单个检测回调也必须了解输入关联、线程、重试、支撑、服务、捕获状态 | 按采集/session、检测应用流程、证据输出拆生命周期 |
| C04 / P1 | [RuntimePorts:39](../../../src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py)、[view adapter:46](../../../src/luggage_planning/luggage_planning/joint_operation/view_execution_ports.py) | 长期端口和单次操作状态混放；view 必须知道 parent/base 内部布局 | 冻结配置、长期依赖、ActiveOperation 分开；显式最小能力接口 |
| C05 / P2 | [placement_prior/contracts:72](../../../src/luggage_planning/luggage_planning/placement_prior/contracts.py)、[view_certification:5](../../../src/luggage_planning/luggage_planning/joint_operation/view_certification.py) | Snapshot/Transform 实为全链类型；“view 专用认证器”实际只是单路径认证器别名 | 明确核心类型归属/语义；标明兼容别名，分批迁移 |
| C06 / P2 | [placement node:1178、1606](../../../src/luggage_packing/scripts/placement_planner_node.py) 同时含 v1/v2 | wire 适配、地图准入、ledger、求解、诊断交织，不易判断某次修改影响哪条路线 | 隔离兼容适配；提取 admitted-input 到求解结果边界 |
| C07 / P2 | [operation_pickup:27、52](../../../src/luggage_gazebo/luggage_gazebo/operation_pickup.py) 读写整个 host；[place_smoke_driver](../../../src/luggage_gazebo/scripts/place_smoke_driver.py) 仍很大 | “拆了文件”但没有缩小理解依赖，必须知道宿主全部字段和调用顺序 | 显式传入调用/记录/地图能力，capture session 单一管理；共享纯 helper 按消费者迁移 |
| C08 / P1 | [source:17](../../../src/luggage_mapping/luggage_mapping/source.py) 与 [snapshot:72](../../../src/luggage_mapping/luggage_mapping/snapshot.py) 都叫 same_planning_content | 前者比 provenance 子集，后者比 native volume/surface；错误替换会改变失效语义 | 不同语义用不同函数名；补版本/身份字段生命周期表 |
| C09 / P1 | [launch:1396](../../../src/luggage_gazebo/launch/sim_world.launch.py)、[runtime_ports:53–77](../../../src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py)、[prepare_node](../../../src/luggage_planning/luggage_planning/joint_operation/prepare_node.py) | 参数名和生效层级跨文件变化，物理策略与诊断预算并排，不能局部判断值的权威来源 | 复用 resolved manifest；声明单位、owner、覆盖链、冻结时机；局部窄配置记录 |
| C10 / P0 | [observer README:4、42、69](../../../src/uld_occ_observer/README.md)、[deployment README:34](../../../deployment_ws/README.md) | 初始阶段说明与现有快照 lease 混用；示例场景路径当前已缺失；现场环境没有适用范围 | 澄清快照租约与执行授权；示例引用现行来源；实机说明绑定主机/ROS/profile |

### 4.1 命名问题不只是美观

C02 是已经存在的文档矛盾。当前 `v1_states._k01_hull` 明确声明 schema v4 的 `inner_size[2]` 是高度 1.48，绝对 ceiling 放在 `ceiling_z_container`；旧 schema 才需要兼容解释。planner 旁边的注释仍说另一种约定，读者必须考古才能判定。

应先纠正注释，并限制新消费者使用 `container_inner_dimensions` 的第三项。已有 `container_usable_dimensions` 和 `container_inner_ceiling_z` 足够，不需要再发明一个高度 API，也不能修改当前几何值来“统一”。旧档案 shim 有复核价值，必须保留。

C08 更危险的地方是两个同名比较函数都“看起来合理”：source 比较包含 `map_revision` 的 provenance 子集；snapshot 比较碰撞相关 native 内容，明确排除 provenance，调用者另查 epoch/config/generation/年龄。建议命名分别表达“source planning identity”和“snapshot collision content”，保持原 truth table。不能为了统一名字而合并算法或把 observation/map/validity 三种版本压成一个。

### 4.2 职责拆分应沿状态所有权进行

Detector 已经有 queue、top-support、suction 等独立模块，不能说算法完全没有拆分。剩余困难在宿主仍统一管理许多生命周期：输入同步、worker/retry、检测 session、当前几何和捕获服务。在一个类里修改其中一个状态，读者很难局部证明不会影响另一个。

建议先画出“状态字段→唯一写入者→撤销/reset 条件”，然后提取 acquisition/session 边界。检测应用流程接收具名采集结果，证据输出接收不可变事件；ROS node 保留装配和 transport。不要新增多个写入者、隐式后台协调器或靠更多锁掩盖状态耦合。

RuntimePorts 文件只有 416 行，但写入 51 个不同 self 属性：模型/clients 与 `plan`、`observation`、`original_source`、`validated`、`owned_payload`、`released`、`finalized` 放在一起。它的难度不能靠行数判断。
view adapter 又通过 parent/base 取得内部依赖，直接设置共享 `rpc.cancelled`。这里是隐式接口和时间顺序依赖的直接证据，**不等于已证明并发 bug**。建议显式区分运行期依赖和单次操作记录，view 只获得需要的读图、认证、调用和记录能力。

这类拆分必须保持唯一 MotionOwnership、旧回调无效、取消时持物安全、重启 journal 和执行前原生再认证。把安全状态机打散到一组互相回调的“小类”会增加成本。

### 4.3 抽象过度主要是隐式协议，不是 Protocol 的数量

`OperationPickup` 拿整个 `host`，读取 ROS clients、domain、images、launch、folder，更新 capture 计数和 active flag。这是一个没有类型签名、没有局部状态契约的宿主协议。拆成独立文件后仍不能独立构造，是 C04 同类问题。

相反，`SnapshotPort` 对 O/G 两个实际 backend 提供窄只读证据接口，有真实替换对象；`ReadOnlyPlanningContext` 明确禁止执行副作用，也有清楚职责。这些不应以减少抽象层为名合并。

5–7 行 re-export 本身不是过度设计。map/source、attachment geometry 的下沉方向已经合理，兼容导入保护旧消费者与对象身份。问题在于新使用者看不出真正 owner，或者误把别名当作另一套实现。先标清 canonical owner、迁移范围及消费者，再讨论删除。

## 5. 应保留的复杂度，以及不是优先目标的代码

| 现有设计 | 保留理由 |
|---|---|
| [mapping snapshot](../../../src/luggage_mapping/luggage_mapping/snapshot.py) 的只读证据与 O/G 适配 | snapshot 不是运动许可；backend 差异集中在边界 |
| [placement_query](../../../src/luggage_packing/luggage_packing/placement_query.py) 的共享提议内核 | 提议/排序与最终运动可行性分离，不能把空间价值当可达性证明 |
| [execution](../../../src/luggage_planning/luggage_planning/joint_operation/execution.py) 的纯状态机和 ValidationReceipt | 副作用、token、取消/旧回调的安全含义可单独验证 |
| [freeze_geometry](../../../src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py) 的一次冻结 | 实测尺寸、抓取变换、保守包络有唯一来源，避免重复余量 |
| prepare_node 的 48 条内部 import | 装配根本来要知道多个实现，不应仅为降低依赖计数拆成隐蔽注册表 |
| 旧 schema 解释、兼容导入 | 历史证据可重判、消费者渐进迁移有实际价值 |
| 已有 production source/install 检查 | 源码可读并不等于受测运行产物一致，交接必须保留这道边界 |

`routing/producer.py` 3,748 行和三个旧 Gazebo driver 很大，但它们所属路线/消费者必须先分清。上轮消费者核查已保留实际使用的 driver，见
[退役报告](HELPER_WIRE_RETIREMENT_20261118.md)。本轮没有新证据允许扩大退役。
同样，实机 Docker/Noetic executor 不能因为仿真 ROS1 参考代码退出而被判为无人使用。
生成 IK、外部 pymoveit2、未进入当前路线的研究实验也不是此次可读性重构的首选投入。

## 6. 共性根因

以下是从当前源码建立的共同机制，不是对某位设计者动机的推断：

1. **迁移更新了实现，未同时更新附近的解释。** 路线默认、高度注释、observer 初始职责说明提供了直接例子。已经有架构规范，但读者最先遇到的 README/docstring 可能仍是旧模型。
2. **文件模块化先于状态模块化。** view/pickup 拆文件后仍接收完整 parent/host；接口签名没有表达依赖和谁能写状态。结果是跳转次数增加，理解范围却未缩小。
3. **不同证据/配置层使用相近或历史名字。** source identity、native content、map revision、observation revision，以及尺寸/坐标不能互换，但局部命名没有始终把差异暴露出来。
4. **同一源码树容纳生产、兼容、研究、验收与现场环境，入口标签不足。** 规模不是问题本身；读者不知道哪些文件可以暂时不读，便会把历史工具和当前核心一起追踪。

项目现有 AGENTS/架构原则已经要求职责、坐标与实测证据；不建议再新增一份泛泛“写清晰代码”的 skill。应把这些原则落实到当前边界、文档例子和行为检查。

## 7. 建议实施顺序与可验收产物

以下均为**后续提案**，未执行、未派发，不宣称已有收益。每阶段范围小到可以独立审阅，避免一次全仓重命名。

### 第一阶段：让读者找到并信任主线（P0）

范围 C01/C02/C10，估计 1–2 个工程日，仅文档/注释及必要文档校验。

- 在现有 `docs/README.md` 下增加接手路线，根入口只指向它；列当前主链、独立服务、兼容、研究、仿真验收、实机入口与 owner。不要新建平行架构树。
- 修正裸启动默认与高度注释；observer 区分快照 lease 和执行授权；场景示例不引用已缺失路径。实机说明写明适用现场，而不是无范围的“本主机”。
- 沿用现有 profile resolver 测试，增加/复用“裸启动、无 profile、CLI override”行为案例来保护有效默认。文档路径检查只验证可定位性，不能冒充启动成功。

验收：上述入口/配置表与实际解析输出逐项一致，活动示例输入文件存在，文档中不再同时给出互相冲突的当前高度语义；没有运行配置或 wire 改动。硬件可运行性仍为 `not_evaluated`。

### 第二阶段：先显式化状态和配置，再拆模块（P1）

范围 C03/C04/C08/C09，分别成小任务，不能以“完成一个大重构”为验收。

- 先提交字段生命周期表和纯边界，明确输入/输出、唯一写入者、失效/撤销、时钟和日志关联；保持调用顺序不变。
- 分开感知 acquisition/session、runtime ActiveOperation 和 view 最小能力接口；用最小 fake 端口即可构造和测试。
- 两个内容比较函数先保留原逻辑，只改可解释名称及调用；以同内容/不同版本、换 epoch/config/generation、过期输入等 truth table 验证语义未变。
- 准备/执行采用窄配置记录，复用现有 resolved manifest 声明参数单位、来源和冻结时机；不新增几何余量、支撑阈值或搜索预算。

验收：正常和失败路径均能关联同一 acquisition/map/operation 身份；乱序/过期/reset/revocation/取消/重启/旧回调等边界的预期拒绝与原实现一致；执行权限仍来自唯一 owner。拆分前后的离线输入矩阵、输出及失败证据需冻结。之后才按已有生产规则做启动预演和完整链回归；不能拿离线等价直接宣称实机通过。

### 第三阶段：降低兼容和工具阅读成本（P2）

范围 C05/C06/C07。

- 为通用规划类型确定窄 owner，明确 PlanningSnapshot 与 MapSnapshot 区别，旧路径 re-export 保留对象身份。
- 独立 placement node 分离 v1 wire adapter 与 admitted-input 求解；fresh lease 和 commit ledger 不复制。
- 工具依赖纯 helper 或显式端口，不依赖整个旧 driver 类；有实际消费者的工具继续保留。

验收：消费者 import/序列化/退出契约、v1/v2 准入与提交行为、source/install 模块布局均保持；每次删除前有实际消费者和安装脚本复核。不要依据文件名、低 import 计数或 AST 未找到引用就判死代码。

### 防止重新付出同样成本

扩展现有检查和评审规则即可：

- 改默认值、字段语义、owner 或入口时，同一变更更新最近 README/docstring 和架构索引；列出对应生效 profile/解析产物。
- 新模块构造器禁止未说明的整个 parent/host 传递；确需传宿主时列出所用能力与状态写入权。审查中用“能否仅凭签名构造最小实例”判断边界，而不是数文件。
- 配置清单由已有 resolved manifest 产生；文档链接/输入路径自动检查，运行行为由解析/准入测试验证。不要只用源码包含某字符串作为行为门禁。
- 兼容入口声明 canonical owner、消费者、保留目的和退出证据。物理坐标/尺寸继续遵守现有冻结契约，不另建命名体系。
- 行数、fanout、self 属性数只做定位与趋势提示，不设任意硬上限，也不作为重构完成标准。

## 8. 如何验证“更容易接手”

本轮没有新工程师参与，因此人因收益为 `not_evaluated`。建议后续用真实接手任务，而不是维护者自评：

| 任务 | 可观察输出 | 当前状态 |
|---|---|---|
| 找出裸启动的有效路线、地图 owner、配置覆盖链 | 指向解析后的配置与实际入口 | 未计时 |
| 解释一个高度和一个地图版本字段 | 给出 frame/单位、producer、失效消费者 | 未计时 |
| 从一箱证据定位失败阶段 | 区分未尝试、准入拒绝、路线失败、执行失败与缺证据 | 未计时 |
| 给定小变更说明影响范围与验证方法 | 区分源码/安装产物、离线行为/运行验收 | 未计时 |

先在当前版本采样，再对改进版本用等价新任务；保留每项耗时、错误判断、求助次数、漏掉的安全边界。单人一次结果只说明案例，不推断平均接手效率或团队成功率。正式门限在有基线后确定，不在这里编造“下降 50%”。

## 9. 本轮验证与限制

静态清单、源码 hash、归档、问题指针及报告链接由
[verify.py](../evidence/project_comprehension/20261118/verify.py) 核对；实际结果见
[verification.json](../evidence/project_comprehension/20261118/verification.json)。
本轮结果：独立扫描与 1,523 项原始清单一致，1,548 个归档输入 hash 一致、源码漂移 0，10 项问题的 37 个源码锚点有效；
`scripts/check_agent_contract.sh` 退出 0，见 [命令回执](../evidence/project_comprehension/20261118/agent_contract.json)。这只是文档与审计输入校验。
工具自身两次早期失败保存在 `attempts/`：collector v0 的语法错误、derive v0 的方法锚点不准确；均在产物冻结前修正。它们不是产品 bug，不能计入项目缺陷统计。

本轮没有修改运行代码，没有执行产品行为测试、仿真或实机，不改变既有验收结论。上轮记录的全局 frame gate 旧路径问题和运行证明过期，也不能因为本报告检查通过而视为已解决。对未逐行人工审查的模块，仅有结构扫描，不声称穷尽全部设计问题。
