# 三个候选清理与 v1 wire 工具消费者复核

本轮完成 D01/D02/D03，以及两个无仓内活动调用者的独立旧 CLI 退役。
三个 Gazebo driver 仍有真实消费者，继续保留。范围内离线行为及隔离安装检查通过；
全流程验收未执行。补查 frame 总门禁发现既有悬空来源，不能报告全局绿灯。

## 身份与边界

- 基线：`8ee7de47191c48ba25a67fced7f1d8ca2e9018df`。
- 冻结计划：`30a4695a0222a9597a5f874e2dc4954cb7fe5f76`，
  `docs/plans/HELPER_WIRE_RETIREMENT_20261118.md`。
- 输入为当前 dirty 工作区；原有 IDL、ROS1、配置等退役改动未纳入本轮提交。
  `baseline.json` 保留起始状态，`source_inputs_before.json` 绑定 667 个相关来源。
- 无 ROS 节点、仿真、控制器或吸附动作。共享生产安装未覆盖。
- 下列结论仅适用于仓内可追踪消费者；无法证明仓外未知脚本不存在。

## 三个候选的实际改动

| 候选 | 改动 | 保留的契约及验证 |
|---|---|---|
| D01 `_copy_segments` | 删除未调用的旧消息复制函数 | 保留仍被真实编码器使用的 `MotionSegment`；其余 place_service AST 与冻结原文件相同 |
| D02 `_build_motion_messages` | 删除未调用的编码器及测试的未使用 import | 保留 `handle_build_v2`、typed 身份、真实 CDR、timed joint legs、place 拒绝行为 |
| D03 `fixed_tool_vertices` / `_mesh_path` | 删除整头投影函数及专属依赖 | 模块保留说明性 stub，维持 module_layout 迁移目标；payload 舱口路由及完整模型碰撞契约保留 |

D03 对应历史机制 `27248965`：固定相机可以留在舱外，整头投影却要求它通过舱口。
原有 aperture 行为用例仍验证这个反例及完整场景端口调用。没有修改间隙、释放高度、
包络膨胀、支撑阈值或候选策略。

## v1 wire 工具 double-check

检查层次为：文本调用、Python AST 导入、CMake 安装、launch/runner 组合、
历史重放和规范清单。37 处 AST 导入是依赖边，不能当成 37 个运行任务。
完整匹配分别在 `consumer_references_before.json` 和 `ast_import_edges_before.json`。

| 工具 | 直接或间接消费者 | 决定 |
|---|---|---|
| `pick_retreat_eval_driver.py` | place_smoke、cargo_map_integrate、motion_occ；typed goto、prior、graph 等测试；CMake 安装 | 保留 |
| `place_smoke_driver.py` | pack_eval、cargo_map_integrate、place_only、m3_three_box；多组行为测试；CMake 安装 | 保留 |
| `place_only_eval_driver.py` | `scripts/place_only_run.sh` 的 `ros2 run`；PF 评测及启动预演 runner；CMake 安装 | 保留，零 Python import 不代表零消费者 |
| `scripts/todo3_pick_driver.py` | 未找到活动代码调用、安装或 launch；历史 Todo3/Todo4 文档引用 | 原字节归档，原路径为退出提示 |
| `scripts/select_place_path_probe.py` | 未找到活动调用或安装；F13 来源清单及历史 ST07 计划仍引用路径 | 原字节归档，保留清单路径和退出提示 |

旧 probe 默认提交 synthetic v1 slots；其 `--v2` 分支只发送空请求，不能作为当前
有效规划案例。两个原路径现在在导入 ROS 前退出 2，报告
`RETIRED_V1_WIRE_TOOL` 并指向当前入口文档。四个真实 CLI 用例覆盖无参数和
`--v2`，毒化 rclpy 可观测地阻止悄悄重接旧链路。

原实现位于 `docs/archive/code/v1_wire_tools_20261118/`，两份归档 SHA256 均与
冻结原字节一致。三个保留 driver 的源码及 CMake 字节未变化，隔离安装的
三个 `--help` 入口均退出 0，且显式 guard 阻止 ROS 初始化。未删除其 wire。

## 实际验证及失败记录

精确 argv、输出、时长、测试 ID 和 JUnit 均在同名 evidence 文件中。
每个确定性案例按环境运行一次；这些结果不估计成功率。
原生生成日志/cache 的空白检查失败原样保留；含尾空白的原字节改用无损 gzip
归档，并记录解压前后 SHA256，未裁剪原日志或修改检查规则。

| 检查 | 结果 |
|---|---|
| 原有规划、独立抓取、launch、aperture、兼容 driver 行为矩阵 | 修改前 158/158；修改后 158/158，ID 集合相同，零跳过或丢失 |
| 安装迁移、安装检查器行为、退役 CLI | 修改后 14/14；其中迁移检查修改前 5/5 |
| 隔离安装上的 typed/CDR 与 aperture 原测试 | 24/24，全部 planning import 来源在隔离前缀 |
| luggage_planning 隔离 CMake/ament 构建安装 | 4 个 C++ 目标真实重新编译并安装；依赖复用有 SHA 清单的完整前缀副本 |
| 官方 `scripts/production/check_install.py --prefix <private>` | 261/261，通过实际 import、源码字节、资源、ament lookup 和旧模块排除 |
| 共享安装前后 | 9,313 个普通文件（排除 pycache）哈希及文件集合相同 |
| frame baseline | 50 个离线案例通过；清单校验 exit 1，见下文 |
| 全局 agent 文档契约检查、差异空白检查 | 退出 0 |

计划中迁移测试的 `unittest discover` 写法与实际 pytest fixture 不符；实际使用
pytest 执行 5 个行为案例，避免将“unittest 收集 0 项”误写为通过。
诊断 launch 测试的实际文件为 `test_hardware_plan_only_launch.py`，已包含于矩阵。

初始 pytest 插件自动加载会在指定文件之外导入 launch-testing 相邻测试，因缺少
外部 fixture 模块而收集失败（0 个受测案例）。完整失败记录保留；随后为纯离线
单测禁用插件自动加载，原矩阵修改前后使用同一环境。没有删除失败测试。

共享安装基线官方检查已有两项 `SOURCE_INSTALL_MISMATCH`：
`joint_operation.preparation_profile`、`joint_operation.runtime`。
本次隔离包从当前来源重新安装，261 项通过；这不代表共享安装已更新。
首次隔离 CMake 配置因复制前缀未向 CMake 暴露 luggage_msgs 而失败；保留日志和
cache，在新的 build_v2 目录显式指定复制前缀的 luggage_msgs_DIR 后构建通过。
没有修改产品实现或共享构建目录来绕过检查。

## frame 总门禁的既有阻挡

`scripts/check_frame_contracts.py --mode baseline` 在 F19 遇到已缺失的
`src/luggage_msgs/srv/VerifyPlacedBox.srv`，exit 1。起始 dirty 记录已包含该删除；
逐行来源审计还发现 F24 引用已删除的 ROS1 placement_planner。
本轮前后缺失来源集合相同，没有新增悬空指针。

本轮更改 F08/F11/F13/F15 关联的源码字节；这些行的历史 proof 在本轮前后均已
不匹配。`frame_inventory_delta.json` 保存逐行结果。未改写历史 proof、修改清单
状态、删行或换 hash 冒充重新验收。当前运行的 frame 重新认证仍为 not_evaluated。
既有 IDL/ROS1 退役工作需要成组处理清单后再运行总门禁。

## 共性原因与预防落实

| 直接案例 | 共性原因 | 本轮落地的预防 |
|---|---|---|
| D01/D02 | 主调用链替换后，旧私有供给方及无用测试 import 未退出 | 删除旧供给；保留现有真实边界、CDR 和拒绝行为测试；核对其余模块 AST |
| D03 | 已撤销的几何假设仍保留辅助实现；迁移元数据又需要文件路径 | 说明性 stub 写清职责和保留原因；复用部署迁移行为检查与 aperture 反例 |
| 五个旧工具 | “默认不调用”“零 import”与“无消费者”混淆 | 同时保留文本、AST、安装、runner 和重放证据；仍被使用的三个不退役 |
| 两个独立 CLI | 历史脚本仍可误入已停止注册的 wire，且旧 --v2 探针会误导 | 原字节归档和清晰入口文档；新增毒化 ROS 的真实 CLI 退出回归 |
| 安装基线偏差 | 源码修改完成不能代表进程实际加载的新字节 | 复用官方安装来源检查，在隔离前缀验证，并保留共享安装偏差而非清空告警 |

继续使用既有 `docs/architecture/validation.md` 与
`.agents/skills/elfin-regression-closure/SKILL.md`，不另造同义流程。
本轮长期新增自动化仅为 `scripts/test_retired_wire_tools.py` 的四项边界回归。

未覆盖：全流程执行、Gazebo/硬件、native 依赖全量重建、当前 frame runtime 重新认证、
仓外未知使用者。工具清理结果不能替代上述验收。

证据：`docs/status/evidence/helper_wire_retirement/20261118/summary.json`。
