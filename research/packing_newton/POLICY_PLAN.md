# 统一放箱策略、失败回放与 Newton 闭环执行计划

目标是让同一批难例在规则与学习策略之间切换，指定权重后能追溯每次决定，并在不同动作之后独立回看、续放和复核。默认保持当前生产行为。第一批可交付结果是 P03 复现原决定、P05 离线换权重、P06 Gazebo 切换。P10 批量比较装箱，P15 才运行 Newton 整机链路。

建议按 P01 → P02 → P03 → P04 → P05 → P06 → P07 → P08 → P09 → P10 → P11 → P12 → P13 → P14 → P15 → P16 合入。下表是直接依赖图，顺序只用于打破并列。P01、P04、P07 各自从新 master 起步。P11 可与 P10 并行，P13 与 P14 可并行。已有 NP 工作从原计划单独回接。每行一个 PR，可以单独检出、验收、回退。共享文件串行落地。

| PR | 直接前置 | 可见变化 | 文件范围 | 操作员复核 |
|---|---|---|---|---|
| P01 | 无 | 只替换位置排序入口 | J/position_batches.py、J/position_ranking.py、J/preparation.py | 否 |
| P02 | P01 | 截断前冻结决策窗口 | J/collection_diagnostics.py、J/position_batches.py、J/decision_window.py、S/collection_capture.py | 否 |
| P03 | P02 | 失败案例索引和规则重放 | S/packing_failure.py、S/packing_cases/、R/fixtures/policy/ | 是 |
| P04 | 无 | 发布模型与观测契约 | W/export/、W/contract/、W/requirements.lock、W/fixtures/ | 是 |
| P05 | P01 P03 P04 | 学习推理和离线切换 | W/serve/、J/ranker_client.py、J/ranker_selection.py、S/packing_failure.py | 是 |
| P06 | P05 | Gazebo 和 Prepare 选择权重 | G/launch/sim_world.launch.py、G/luggage_gazebo/operation_launch.py、S/simulation.py、S/rehearsal.py、J/prepare_node.py、J/preparation_search_policy.py、J/search_configuration.py | 是 |
| P07 | 无 | 把 H1 启动接线移到新主线 | L/launch/hardware_{packing,pick}.launch.py、L/luggage_planning/deploy/hardware_packing_launch.py、仅必要的拾取入口透传 | 是 |
| P08 | P06 P07 | 实机入口切换与只规划验证 | L/launch/hardware_{packing,pick}.launch.py、L/luggage_planning/deploy/hardware_packing_launch.py | 是 |
| P09 | P05 N4 | Newton 逐箱分叉和恢复 | R/episodes/、R/sensors/、S/packing_episode_reference.py | 否 |
| P10 | P09 N2 | 批量配对与故障回归 | R/evaluation/、R/runtime/、S/packing_compare.py | 是 |
| P11 | P09 | 同一任务的训练与导出 | W/training/、W/export/、W/fixtures/train/ | 是 |
| P12 | P10 | S20 逐段轨迹复核 | R/arm/、S/packing_arm_reference.py | 否 |
| P13 | P12 | Newton 控制和吸附反馈 | R/devices/、S/packing_control_reference.py | 否 |
| P14 | P09 P12 | 随臂观测和来箱检测 | R/sensors/wrist/、S/packing_sensor_reference.py、R/fixtures/sensors/ | 否 |
| P15 | P06 P13 P14 H3 | Newton 运行生产整机循环 | R/cell/、S/packing_cell.py、L/luggage_planning/deploy/newton_ports.py、独立启动文件 | 是 |
| P16 | P08 P10 P11 P15 G1 H4 | 合并回归和现场留出核验 | R/evaluation/integration/、S/test_packing_policy_integration.py、S/POLICY.md | 是 |

`L=src/luggage_planning`，`J=L/luggage_planning/joint_operation`，`G=src/luggage_gazebo`，`S=scripts/production`，`R=research/packing_newton`，`W=research/packing_learning`。每行可配套修改所列模块的测试、最近说明、安装清单和同一入口的参数透传。新增高度消费者先在 AGENTS.md 声明。W 是可独立安装的模型适配包，训练资产和原训练方法保留在同级训练仓。所有 PR 都在本工作区开发。没有跨仓写入或生产导入旧 ROS 包的要求。

## 主线、前置和并行工作

- 计划编号 `PE-v1`，拟议任务 `PACKING-POLICY-20261212`，generation 1。每行拟任 `eng/codex/gpt-6`，P16 为 integration，其余为 subtask。所有行 `dispatch_ready=no`，当前只交付计划。精确计划版本以[评审记录](../../docs/agents/reviews/2026-12-12_2256_np-policy-plan.md)中的文件 SHA-256 为准。各行沿用基线、公共验证、样本、阈值、失败归档与本行条款。
- 编写基线 B0 是本机 `master d762121a8b20a5c5d948431dc9036a9e85a881cf`，含事件拾取、测量历史、独立地图归属和录制。查询时 GitHub 的 `origin/master abd4cfe8cd32b57dfe755983b7a1965cdbd83c9d` 落后 40 个提交。远端建 PR 前先确认目标含 B0，避免携带整批无关历史。未合入的轨迹或感知分支不作基线。后续若已合入，按最新 master 重新比较接线、时序和证据。
- 旧试合并 `d776800993598e19de43bbd9009c250b26b5a449` 基于 `cf86dbb789ca6765d2ccd1426e1119bcc9a75d32`。禁止整支覆盖。三方试算在两个硬件启动文件有冲突，规划 README 也有交集。P07 只重放 H1 行为，保留新主线的 `map_owner`、拾取组合启动、原始时间戳和本地记录。旧 H1 关于 Prepare 的额外校验仍暂缓，H3 仍只共享已确认的 `advance(state,event)`。扩大现有模块重构范围先确认。
- [NP-v1 原计划](PLAN.md) 摘要 `6954cb139a5b6f2cb019314327bcd86da735c42b9780a9029a2bbc24ed53c3a5`。按原 PR 分开迁入，不复制旧分支祖先。C1 `004d116c`、N1 `066eff03` 可独立回接。C2 离线 `4772309f` 等 C1，N3 `bd60fc79` 等 C2 离线与 N1，N4 `942373c1` 等 N3。N2 `92f37b89` 等 C1 与 N1。每个旧 PR 同样从最新 master 新开，按原 U/L/P/E、操作员复核和新安装重验。保留试合并版的多入口注册校验。`OFFLINE.md` 取上述试合并版本，允许合成对照。P07 接续 H1 的启动接线范围，未验条件不结项，P09 与 P10 合计覆盖 N5，P12 接续 N6。原有已认领任务沿原讨论串升代，避免重复派发。
- P01 至 P08 只需原始档案，不依赖 Newton 运行时。P09 可先在 N4 合成对照可用的隔离树开发。正式合入依赖表中前置通过。需要手扫记录的条款独立留证，不能因离线实现提前完成就判通过。N2 GPU 性能未过，N4 留出数据与 C2 现场复测未齐，均保留原判。P10 不得将 CPU 功能一致充作 GPU 达标。H2、H3、H4、G1 依旧按原计划独立验收。P16 引用其结果并追加策略对照，不重写 I1 的三端要求。若现场数据未到，离线可交付，现场栏明确未评。
- 派发时核对 B0 及前置均已在最新 master，冻结完整 B、计划摘要、代次、前置 Result 与输入清单，按主工作区讨论串认领和完成。每 PR 独立 worktree，从 B 建 `feat/pe-pNN`。只在本 worktree 构建，协调文档留主工作区。既有优化叶节点和容量战役维持原约束。本计划不重开旧战役。先验证 B，再验候选提交 C，合前从当时最新 master 另建干净试合并 M，重跑该行和受影响前置。主线变化重新测 B 与 M。冲突按所有者解决，不能整文件选一侧。记录 B/C/M、合入提交、完整命令、证据、交互复核。运行前后 `git status --porcelain --untracked-files=all` 为空且源码、安装、输入、锁和权重摘要不变。开关回退先结束当前会话，再以原生配置启新会话。回退代码按依赖逆序，不删旧案例。

## 用户如何选策略

以下为拟交付语法。P05 增加离线重排，P06 增加仿真参数，P08 透传硬件入口。各进程启动时选定，一场会话固定一个组合。第一版没有运行中热换模型。

| 选项 | ROS 或 YAML 字段 | 语义 |
|---|---|---|
| 现有搜索和规则 | `operation_search_mode`、`operation_placement_policy` | 保留原 `legacy`、`priority` 及搜索约束。默认 Gazebo profile 为 canonical 加 legacy，硬件外层为 legacy 加 legacy。原生 priority 仍要求 batched 或 canonical |
| `--position-ranker native` | `operation_position_ranker:=native` | 默认关闭学习排序。不得带非空权重，不导入 Torch，不启动推理进程。省略时保持旧任务标识、原顺序和原性能路径 |
| `--position-ranker learned` | `operation_position_ranker:=learned` | 仅 batched 和 canonical。按模型有效分数降序排完整待排位置，平分按稳定位置 ID |
| `--position-ranker hybrid` | `operation_position_ranker:=hybrid` | 同样需要权重。只重排原生顺序前 min(4,K) 个，把后缀原样接回。4 为本版固定的试验值 |
| `--policy-weights /绝对路径/model.safetensors` | `operation_policy_weights:=/绝对路径/model.safetensors` | learned 和 hybrid 必填。配套同目录 `model.json`，同名不同内容必须重新验证。只允许本地受支持的模型格式 |

```bash
# P05，在已安装的 Humble 工作树，CASE 是 P03 的完整决策窗口
/usr/bin/python3 scripts/production/packing_failure.py rank --case "$CASE" --out "$E/native"
/usr/bin/python3 scripts/production/packing_failure.py rank --case "$CASE" \
  --position-ranker learned --policy-weights "$WA" --out "$E/learned"
/usr/bin/python3 scripts/production/packing_failure.py rank --case "$CASE" \
  --position-ranker hybrid --policy-weights "$WB" --out "$E/hybrid"
# P08，隔离环境验证服务接线，启动本身不发起放箱
scripts/production/run.sh ros2 launch luggage_planning hardware_packing.launch.py \
  plan_only:=true operation_run_dir:="$E/preview" map_owner:=local \
  operation_search_mode:=batched operation_placement_policy:=legacy \
  operation_position_ranker:=learned operation_policy_weights:="$WA"
```

- ROS 显式参数优先于 profile，缺省继承现有值。排序器和权重作为一组解析。显式切 native 同时清空继承权重，显式传非空权重与 native 冲突时拒绝。未知模式、只给权重、路径不规范、不可读、摘要错误、维度或预处理版本错误、未支持的搜索模式、启动探针失败均在接单前拒绝。显示错误类别和实际解析值。CLI 对参数和权重错误返回非零，ROS 启动失败不留下可接单的服务。学习开关明确绑定当前单箱任务。不得自动换搜索模式、下载权重、加载任意 Python 对象或静默降级。
- 记录模型结构、特征与归一化版本、来源、场景几何兼容标识、权重及清单 SHA-256、推理版本、设备与参数。加载时校验实际读取的字节，常驻只读，换文件不改变当前会话。绑定启动回执、Prepare 身份、决策及结果。原生 `SearchConfiguration.identity` 依赖 repr，避免加默认字段改变历史摘要。模型进程独立于 ROS 和 Newton，通过会话私有本地通道传递纯数据，限制包长和超时。断连、超时、过期、响应错序、重复或缺 ID、有效分数非有限，终止该决策并留证，零未授权派发。区分无候选、策略错误与环境中断。
- 在 [PositionBatchSource.next_batch](../../src/luggage_planning/luggage_planning/joint_operation/position_batches.py#L132) 内保留抓取分支排序，归并后冻结本轮待排表，再由选定排序器排序，之后才做层准入、截断和原调度。上轮未派发位置必须在表内。原生适配保留比较器及原有顺序依据。空窗口让出与来源耗尽分开。合法排序也要通过原几何、运动认证、版本和执行检查。任何策略都不能写地图、控制机器人或跳过复核。
- 一次输入为当前来箱、观测截止、O 快照摘要、有效及未知掩码、实测抓取域及待排位置。稳定位置 ID 保留精确中心、水平朝向与支撑上下文。候选、抓取绑定与位置分表。窗口摘要绑定请求、地图代次、预算、游标、全部位置及其公开特征。排序输出是有效 ID 的全排列。批量特征为 `[B,K,F]`，有效掩码为 `[B,K]`，跨批仅用会话、分支、世界、窗口身份路由，ID 和隐藏真值不进网络。中心是容器绝对坐标，尺寸是长度，栅格相对高度按原场景转换。未知不当空闲。首版固定当前一箱，五选一另做研究。

## 每个 PR 共用的 verification process

下文 U 是行为测试，L 通过已安装的真实入口核验，P 是性能与资源，E 是原始证据。每行先准备一个能识别错误行为的反例，交付后重跑正反例。复核栏为“是”的行在合入前由操作员看过命令、正常输出、失败输出和回退结果。已有 NP 交互复核仅沿用未更改的界面。所有勾选保留为空，执行时记录在该 PR 的 Result，勿就地修改冻结计划。

**工作树验证。** 每次设 `E=<主工作区>/docs/status/evidence/newton_policy/PE-v1/<PR>/<完整提交>/<新运行号>`。工作区命令一律先加载环境。已有共享 install 与 B0 的拾取模块不同，不能拿共享安装判新代码。下面的 S 是 B/C/M 的公共探针，正式环境禁止临时把源码模块放在安装前。

```bash
source scripts/setup/env.sh
scripts/production/build.sh --evidence "$E/build"
scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output "$E/install.json"
source scripts/setup/env.sh
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export ROS_LOG_DIR="$E/ros_logs"
export PYTHONPATH="$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PYTHONPATH"
/usr/bin/python3 -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
  src/luggage_planning/test/test_position_batches.py \
  src/luggage_planning/test/test_priority_policy.py \
  src/luggage_gazebo/test/test_operation_launch.py \
  src/luggage_planning/test/test_hardware_packing_launch.py
```

检查构建和安装退出 0、安装检查通过、模块来自本工作树安装或其受控链接，再用 S 的 pytest 选项跑各改动包 `test_pe_pNN*.py` 和涉及的原始用例。各 PR 交付本行正反例、命令与期望清单。B 尚无新增命令时将同一只读输入驱动独立存放，锁定驱动摘要，不能在 B 预装候选实现。原项不得丢失或新增跳过。安装后用实际 CLI、ROS 服务、存档读者或训练进程做 L，不得用 pytest、字符串搜索、仅打印配置或模拟推理代替。CLI 输出和进程退出状态都要核对。默认一组确定性输入一次，表内所有不变量逐例符合，任何违规即失败。每项要求 100% 通过所列契约，不由此估算现场可靠率。无样本、依赖缺失、失败未重现、关键证据缺失记 `not_evaluated`，不可勾通过。启动失败和基础设施中断单列，不能从分母删除。

**独立环境。** 用本机 Ryzen 9 9950X3D、RTX 5090 作目标机，核对设备、驱动、CPU 亲和性、负载、内存和可用盘。Newton 沿用 N1 独立 wheel。W 在新隔离目录使用 CPython 3.12.13、Torch 2.11.0、safetensors 0.8.0，按独立锁文件装包。P11 训练扩展固定 Isaac Lab 3.0.0、Newton 1.6.1、Warp 1.17.0、MJWarp 3.12.0，实际依赖解析与 GPU 探针必须通过。两个外部包在未加载 ROS 的新进程按各自 wheel 和锁安装，记录包来源，禁止继承相邻仓路径。下面的 `packing-ml` 表示 W 安装后可执行文件，`packing-newton` 表示 R 安装入口。工作区工具和测试始终用 `/usr/bin/python3`。训练数据、权重、虚拟环境不入库。不得向默认生产构建增加这些依赖。

**公共性能门 P0。** 先测同一 B，再分别测 C 和 M。用 `/usr/bin/time -v` 包住 S，不计编译。各热身一次，B 先行、交替各 5 轮，记录全部墙钟和峰值 RSS。候选墙钟中位数增长大于 max(0.5 s, B 的 10%) 或 RSS 中位数增长超过 15% 即失败。各行 P 另测指定入口。先跑同负载 B，缺功能时记 unsupported 并测原生近邻路径，不记为零。新功能按绝对门槛或同版参考判定。除单次现场和整机评分外，均冷启单列、热身一次、5 轮。时间从输入就绪到结果可读，包含排队、通信和必要写盘，GPU 计时前后同步。每轮 p95 用最近秩，取 5 轮对应统计量中位数，另报原值、范围和最高内存。极差大于中位数 30% 标不确定，保留原值并在隔离条件复测，不挑好轮。训练更新、冷启和吞吐分别计。资源上限取所有轮最大值。阶段计时默认 5 轮，只有明示 10 次、20 次、40 次等有限次数的单独时延样本直接合并计算 p95，不与五轮相乘。B/C/M 必须同输入、同路径范围、同实际工作量。速度比较另附阶段计时、CPU 和显存高水位，不能用提前退出换速度。本文阈值是建议的工程门槛，未实测的绝对值均不代表现有能力。

**样本表。** 冻结生成配置、原始文件摘要和期望到各行输入清单。训练、调参和留出按物理布局族划分。同一布局的重扫、增强及动作分支不得跨集合。

| 代号 | 固定样本和预期 |
|---|---|
| D | P01 固定可控时钟，按原 position_batches 夹具构造 0、1、8、16、17 个有效位置，各有 2 个不同抓取和 1 条重复绑定。含平分、同位置相反工具航向、上下层、先让出再有候选、取消与超时。批大小 8。B 保存 batched 和 canonical 各配 legacy、priority 的原生窗口及派发，等于候选的比较在同配置内进行 |
| X | 新主线索引的 [58256892 失败](../../docs/status/perception_recording_20261212.md)。从 `docs/status/evidence/orin_perception/20261212/integration/history/live/event` 的首证书关联 branches.jsonl、准入记录和执行回执。原判准入通过，复核 178/475，终态 INCOMPLETE。普通 trace 缺剩余位置，完整重排未评。另取同索引 physics5 的三次 Pick 成功与测量历史为对照 |
| W | P04 用种子 17、29 训练两个小型单箱排序器 WA、WB。训练样本为 64 个规则生成的 8 位置合成窗口，使用 P04 冻结的公开特征布局和可变长掩码，按中心 x 严格升序和降序分别给标签。独立 16 个镜像与平移窗口验收，x 无并列，首选应相反。仅验证接线。另有同级训练仓已归档 H 模型原任务样本，按原清单锁定权重和预处理，单列兼容结论 |
| F | 沿用 NP-v1 的 F0 空仓、F1 地面通道、F2 双箱平顶、F3 遮挡分叉、F4 失撑、F5 推挤。合成版和现场版身份分开。F3 的 [历史重判](../../docs/agents/eng/2026-12-12_2244_np-policy-and-failure-replay.md) 只证明固定目标结果 |
| Q | 沿用 NP-v1 的 F0 至 F3 × 正反三箱顺序 × 种子 0 至 31，共 256 对。正序 inch20、carryon、inch28。扰动表按 NP-v1 的布局、顺序、种子和箱序 SHA-256 生成。调参只用 32 至 35。各对固定初态、可见来箱、外生扰动、时间步、求解器与预算。不同动作后各自更新观测，禁止串用历史未来帧 |
| H | 现场按 NP-v1 的 H-F 地面、H-S 双箱叠放、H-U 缺测。H2 前不假设现场已有数据。无实测物性时只交付明确标注假设的离线对照 |

Ttrain 由 W 的训练清单固定 8 个非 F 布局族。用种子 100 至 107 各生成一个双箱合成布局，箱体与参数分布取 C2 合成生成器，逐项公布初态、箱序与物性，拒绝与 Q、现场及校准集同源。16 个校准窗口取另外 16 个独立布局族，种子 200 至 215，每族取首个至少两个合格位置的决策。冻结前若样本不足须补齐并重审清单，不得在计分中换样。W 的训练与推理测试随各自 wheel 独立运行。P11 训练适配使用 W 的独立运行环境，通过 P09 环境端口取数，避免引入第二套地图和支撑规则。

**整机运行 Z。** 使用 [独占与退出规则](../../.cursor/rules/sim-lifecycle.mdc) 和 [NP 的 Z](PLAN.md#z-生产仿真复核步骤)。Gazebo 须检查进程与 PID 文件，有栈排队，独占 domain 7，关闭 GUI 和 RViz。每个配置从当前安装的 joint_operation.profile.yaml 复制，保留原始默认配置对照。另生成 event 测试配置，仅显式设置 `runtime.pickup_mode=event`、`runtime.pickup_in_process=true`。两者均记录完整解析值，旧 5 ms 特例不得冒充默认场景。P06 起按如下过程将同一组选项传给 rehearsal 和 simulation。

```bash
export ROS_DOMAIN_ID=7
SEM="$HOME/.cache/elfin-semantic/20261112-operation-g1"
FLAGS=(--position-ranker learned --policy-weights "$WA")
COMMON=(--semantic-deps "$SEM" --build-receipt "$E/build/manifest.json" \
  --profile-config "$PROFILE" --domain 7 --occupancy-backend observer --observation-sources lidar)
scripts/production/run.sh /usr/bin/python3 scripts/production/rehearsal.py \
  --evidence "$RUN/ready" --wall-time-s 600 "${COMMON[@]}" "${FLAGS[@]}"
# 仅 STARTUP_READY、捕获健康、退出干净才执行下一条。RUN 是当前配置的独立新目录。
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence "$RUN/live" "${COMMON[@]}" "${FLAGS[@]}" --start --box-count 1 \
  --capture-physics --capture-suction-inputs --map-initialization observed-only \
  --entry-survey-config scripts/production/config/entry_survey_v2.json --case-disk-limit-gib 64
```

B 不传新参数，原生对照设 `FLAGS=()`。按各行替换参数。三箱使用 `--three-box` 替换 `--box-count 1`。启动排练在 600 s 总预算内可重试，逐次保存错误、耗时、就绪率，不耗种子。评分前按 Z 先做不计分的 entry-survey-only 勘测，要求 ENTRY_SURVEY_COMPLETE 且无派发。进入评分后每种场景配置只运行一次，失败不改程序就地重跑。先保全证据，调用 [stop_sim.sh](../../scripts/stop_sim.sh) 并查残留。现场只规划必须先隔离真实执行与真空通道，使用回放或独立现场授权。计划不授权机械动作、发布或合并。

**每行 E 的最低证据。** T0 保存版本、脏状态、profile、模型、输入、环境、时钟、命令、运行起止、退出、资源、分母、清单及摘要。T1 所有判定携带请求、阶段、时戳与帧、身份、时延、计数、首因、丢帧和资源。T2 用已有 ring，在失败、拒绝、超时、崩溃或不变量破坏时冻结。必要时 T3 仅加首个异常模块的诊断，不与性能试验混用。

| 边界 | T1 与触发 | T2 内容和窗口 | 上限与复核 |
|---|---|---|---|
| 来箱、手扫、回看 | 采集键、相机与地图代次、积分、丢帧、异常覆盖 | 沿用 NP 前 10 s 后 5 s，并以实际阶段延迟核对覆盖。拾取和落箱分别触发。保留原始 RGB-D、LiDAR、关节、TF、标定、QoS、支撑测量历史和本地 Pick | 每窗 12 GiB，沿用原生 bag 与旁路，ros2 bag info、拾取重放、C1 |
| 窗口和推理 | 输入及输出哈希、队列、选择、时限、失败码 | 上一决策到后继新观测，冻结原地图和来箱、预算、准入、所有待排绑定、原始分数及派发。实际权重按摘要引用 | 每触发 2 GiB，JSONL、NPZ、CDR，P03 inspect 和 rank |
| 规划和执行 | 采用分支、证书、执行、回看、账本、异常位移 | 动作前到提交或停止。场景、IK 种子、碰撞世界、请求响应、轨迹、吸附释放、关节反馈、接触和最后快照 | 每触发 8 GiB，原 CDR、压缩轨迹和 JSON，原准备重放及 P12、P15 |
| 批量与训练 | 世界、种子、动作、步数、有效掩码、终态、资源异常 | 最近可恢复点至第一个分歧后一箱，物理状态、RNG、游标、策略历史、模型及优化器身份与中断位置 | 每例 1 GiB，按内容去重，P09 restore 或 P11 resume |

每次运行总量 ≤64 GiB，本计划在线存储上限 512 GiB。原始档案只读按摘要引用。按阶段校验数量、窗口、时间关联、完整性和实际可读性。写失败或空间不够先保留已写部分再停止，记证据不完整。旧 bag 保留原格式，封存用无损 Zstd 并验恢复，清理按仓库证据规则另行处理。采集开销用 P02 测，失败增强开销单列。满足原计划的更严格预算。以下 P 均包含 P0，每行 E 都附上述公共项。

## 逐项实施与验证

### P01 只替换位置排序入口

- [ ] 前置 无。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P01。先固定 B 上的规则行为。只提取完整位置窗口排序函数，沿用 placement_position_key 与 layout_order。原生路径不复制地图，不增加跨进程调用。
- [ ] U 用 D 验证同位异抓、原始平分、跨批增补、层预算、早停和续搜。反转原生首两位必须让对照失败。原配置摘要逐字节相同。
- [ ] L 在 B 和候选安装上通过公开 PositionBatchSource.next_batch 连续读 D 到耗尽。用脚本化时钟逐项核位置、对应抓取顺序、已派发 ID、层额度和停止原因。再对原生准备夹具各跑一次完整 Prepare，证书分支和拒绝码相同。
- [ ] P D 每配置循环 100 次，计从首个候选到最后派发的总墙钟，中位数不超过 B 的 1.05 倍加 5 ms。
- [ ] E 保存 B/C/M 顺序与余额、首差异、准备响应、配置身份，默认路径无推理子进程。

### P02 截断前冻结决策窗口

- [ ] 前置 P01。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P02。沿用 ELFIN_PLACEMENT_COLLECTION 与 AdmissionReplayStore。在截断前冻结候选、原观测引用与路由身份，保存策略顺序、原调度和执行关联。写入失败仅影响取证健康。
- [ ] U D 的 16 位置例应先记录 16，再派发 8，其余 8 保留。强制先让出、增补绑定、空集、磁盘额度耗尽、截断文件和错摘要。取证失败不得修改计划。
- [ ] L 用真实安装 Prepare 及原测试夹具，分别关闭和开启收集跑四种 D 配置。独立进程从落盘事件复原所有窗口，逐位置匹配原调用方，核对原始前缀、后缀和拒绝码。用小额度重复负例，保留错误且不得报可回放。
- [ ] P 每配置 100 次 16 位置窗口，比较同版本开关和 B。开启较关闭总中位增量 ≤10% 加 20 ms，关闭相对 B 按 P01。T1 每请求 ≤64 MiB。
- [ ] E 窗口摘要、原始与复原 ID 顺序、实际派发、捕获健康、额度与增量字节。

### P03 失败案例索引和规则重放

- [ ] 前置 P02。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P03。索引现场、Gazebo、Newton 已有记录。只写派生清单。按地图、准入、完整排序、Prepare、原动作、可分叉场景分别报告可用性和缺项，保留 C1 的原分级。
- [ ] U 故意去掉任一待排 ID、历史测量、TF、哈希或物性，分别降低相关能力。跨请求混用、伪造未来观测、损坏文件必须拒绝。完整案例必须能恢复原生排序。
- [ ] L 交付并逐案运行 packing_failure.py import --run 原目录 --out 新目录、inspect --case 新目录、rank --case 新目录 --out 另一新目录。P02 的 D 恢复原顺序。X 重判准入通过并显示执行复核失败，拒绝整窗重排。physics5 按原历史恢复三箱测量。使用前述架构稿中本地重判脚本所指向的 F3-open 与 F3-blocked 存档重现一通一堵，错图拒绝。对 R5/R6 仅用旧 C1 归档做降级对照，禁止升级为整机案例。
- [ ] P 先测 B 的 replay_placement_admission.py。每轮 D、X、F3 各新进程读 10 次，索引后 inspect p95 ≤2 s，单候选重判中位数 ≤B 同档案的 1.2 倍加 0.2 s。初次索引单列。
- [ ] E 保留可读清单、缺项、回放指令、逐阶段新旧结果、原始路径摘要，复核导入和未评界面。 合入前记录操作员复核。

### P04 发布模型与观测契约

- [ ] 前置 无。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P04。定义公开特征、有效掩码、场景与模型清单。独立工具导出 safetensors 和验证向量。先支持单箱排序器，再检查冻结 H 的特征兼容。缺旧箱集合或队列时给出 incompatible，不补真值。
- [ ] U 拒绝错几何、错版本、错误归一化、特征列互换、摘要或形状不符、非有限值。验证单位、容器轴向、层高、未知掩码和填充。改变未来来箱和物理真值，公开特征不变。
- [ ] L 独立环境运行 packing-ml export --source 训练产物 --out 新目录，再用 packing-ml check --weights 权重路径 --vectors 原模型参考文件。WA、WB 各 16 个新窗口，在原进程、独立 CPU 和 CUDA FP32 三端核对有效分数最大绝差 ≤1e-5、首选完全一致，两模型首选相反。旧 H 从同级仓 artifacts/h-rloo-v12-cosine-conv-delta-swept-20261212/REPORT.md 的冻结身份追到原模型，单独报告原任务向量对照或有字段依据的拒绝，缺旧资产不得声称旧权重可用。
- [ ] P B 先测原训练端同向量推理。每轮 32 窗口 × 8 位置重复 100 批，GPU 同步后每批 p95 ≤50 ms，模型冷加载 ≤30 s，推理峰值显存 ≤4 GiB。
- [ ] E 独立安装回执、来源和许可、锁、两份模型和清单摘要、逐样本误差、旧 H 兼容矩阵，复核发布和拒绝输出。 合入前记录操作员复核。

### P05 学习推理和离线切换

- [ ] 前置 P01 P03 P04。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P05。用私有会话推理进程提供 rank，安装离线三个模式。明确 worker 启动、就绪、取消和回收。每次推理上限为 250 ms 与剩余决策时限较小值，冷启在接单前完成。
- [ ] U 覆盖三种模式、权重缺失或多余、文件替换、错误摘要、旧窗口响应、重复或缺 ID、非法分数、空表、超时、进程退出。混合模式只有前四位可变。并发反序返回不能串分支。
- [ ] L 按前述 P05 命令，在 D 的完整非平分 8 位置窗口和 W 留出向量上跑 native、WA、WB、WA、hybrid、native。连续 WA 结果一致，WB 在 W 指定窗口改变首选，混合后缀与原生相同。会话中替换文件不能改变已加载身份，新进程必须重校验。杀掉本次 worker 后得到明确错误和零派发。原生在无模型依赖环境通过。
- [ ] P 以 B 原生重排为参照。常驻进程每轮发 200 个 16 位置请求，含编解码与排队的 p95 ≤100 ms，超时为零，原生路径中位增量 ≤5 ms。冷启和模型加载另报。
- [ ] E 保存窗口、选项、模型及 worker 回执、分数、顺序、错序拒绝、隔离和退出记录。 合入前记录操作员复核。

### P06 Gazebo 和 Prepare 选择权重

- [ ] 前置 P05。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P06。打通 simulation、rehearsal、严格 profile、Gazebo launch、Prepare 到排序器的选项。原规则的 priority 分支、抓取排序和认证不变。新增参数按会话绑定，启用模型须有加载回执。P06 只向关联服务传递验证过的运行配置，实际推理沿用 P05。
- [ ] U 验证 YAML、CLI、缺省与冲突解析，原生旧 profile 零变更。两种批搜索分别配两种原规则和三个排序器。legacy、shared、joint 配学习端均拒绝。缺权重或错模型在接单前失败。验证推理时延计入预算。
- [ ] L 走 Z。默认配置无参数跑一箱。event 配置依次跑 WA、WB、hybrid 和显式 native 各一箱。比对解析值、进程实际摘要、首个完整窗口离线复算、层调度、证书与执行回执。至少一个多位置窗口实际改变派发，必须可在同窗反事实重排解释。默认须完成一箱。实验分支须获得可归因的执行或明确规划拒绝，不能出现错误授权、崩溃或无记录中止。错权重一次仅跑启动负例。另跑固定 D 经 Prepare 的 WA/WB 确定性换序。
- [ ] P B 先测同配置 native。用 20 个固定 D 请求各跑五轮，已就绪 Prepare 的新增排序 p95 ≤100 ms，native 请求中位增量 ≤5% 加 20 ms。Z 单次周期耗时只报告。
- [ ] E 提供同窗原生与模型顺序、被实际派发和最终实际执行的 ID，并存两套 profile 的拾取、录制、回看和拒绝证据。 合入前记录操作员复核。

### P07 把 H1 启动接线移到新主线

- [ ] 前置 无。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P07。在 B0 现有拾取组合入口确认谁发布吸附域，缺的才补。把 plan_only 传入现有硬件入口。保留地图归属和请求身份。只做 H1 启动接线，避免向旧 detector 结构回滚。
- [ ] U 跑原 hardware_pick、hardware_packing、H1 行为用例及 local/external、continuous/event、plan_only 缺省和 true 的笛卡尔积。状态冲突或双地图配置拒绝，验证解析后执行与真空端实际类型。
- [ ] L 隔离机械设备网络和控制端。用安装入口显式 plan_only，分别接本地与外部 O 的回放数据和 event 来箱。服务回执指向同一请求、图源和抓取域，只有一个地图写者，执行、真空、启动运动为零。断开外部 O 后查询明确失败，无本地替代。按 NP 的 H1 核对现场实测部分，缺设备另标未评。
- [ ] P 对 B 新主线硬件启动描述与候选各展开 50 次，墙钟中位增量 ≤10% 加 50 ms。只规划已安装服务就绪 ≤120 s，不计人工接线。 按 H1 交替两份已捕获检测共 40 次，冻结返回 p95 ≤1 s，关联错误为零。
- [ ] E 冲突解决摘要、实际节点参数、图归属、来箱请求与拾取回执、服务审计和零运动证明，沿原 H1 讨论串报告。 合入前记录操作员复核。

### P08 实机入口切换与只规划验证

- [ ] 前置 P06 P07。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P08。把同一组开关透传硬件入口，启动即校验。省略参数保留原默认。只规划和真机共用推理契约，启动不给 Execute 权限。
- [ ] U 两种地图归属各验证默认原生、显式 batched/canonical 配 WA、WB、hybrid，漏选搜索模式、缺文件和错几何均启动拒绝。取消和超时不能触发执行。旧计划不跨模型会话复用。
- [ ] L 先按 P07 隔离。对 canonical 使用已审定的场景几何配置及对应标定，保持硬件既有约束。用 P08 示例对同一已冻结来箱用 WA、WB、native 三次新会话，逐次主动发 Prepare，不发 Execute。用相同窗口离线重排复核，检查硬件端实际模型摘要、候选、拒绝或准备结果和零执行。再用 H2 的 H-F、H-S、H-U 对照现场单列，现场未齐不声称部署通过。
- [ ] P B 先测原生只规划。每轮在隔离端回放 20 个同输入 Prepare，原生中位增量 ≤5% 加 20 ms，模型就绪后每次排序 p95 ≤100 ms。冷加载 ≤30 s。
- [ ] E 操作员查阅启动、错配、回退与只规划结果，附模型回执、原请求、实际选择和硬件通道隔离证据。 合入前记录操作员复核。

### P09 Newton 逐箱分叉和恢复

- [ ] 前置 P05 N4。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P09。实现 N5 单世界循环和独立复位。Humble 侧生成真实准入窗口，外部物理进程执行给定工具动作，返回传感器观测供生产 O 积分。每轮只取首个合格目标，失稳、越界、旧箱位移、无解或无新图按首因终止。标明箱体级。
- [ ] U 原动作与换策略分开。污染首放以后的旧点云、未来箱序和其他世界状态不改变本世界。注入丢图、重复提交、错误地图、快照缺速度或持箱状态，拒绝推进或退回完整稳定边界重演前缀。
- [ ] L 交付 packing_episode_reference.py 导出的决策输入和 packing-newton episode --case 案例 --out 新目录，支持前述排序参数和 --restore 快照。沿用 N3 离地与末态等全部判据。先跑 F3 两种给定首放，均落稳且同一后继目标一通一堵。再让 native 和 WA 各跑 Q 的 8 个种子 0 起点，首放由策略决定。首放后各恢复一次，终态与连续运行相同，静止中心差 ≤1 mm、角差 ≤0.1°。F4、F5 必须检出失撑、邻箱移位。
- [ ] P B 测 N3 加 N4 对同一首放的固定回放。每轮 8 个起点各一步，新增决策及持久化墙钟中位增量 ≤每步 2 s，峰值显存 ≤28 GiB。
- [ ] E 逐步观测和状态摘要、工具动作、终态、首因、恢复命令、所有世界的分支关系。不得将给定动作对照记为自主选择。

### P10 批量配对与故障回归

- [ ] 前置 P09 N2。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P10。完成 N5 配对、调度、失败导出和首分歧报告。并行保留 CPU 参考与 GPU 路径。每个世界的局部失败不能终止其他世界。
- [ ] U 相同策略与输入零差异。重复世界、漏配、偷读未来、跨世界、丢观测、提前退出漏计、重启重复计分均检出。置换世界顺序与尾批掩码不改变结果。
- [ ] L 运行 packing_compare.py --suite Q --baseline native --position-ranker learned --policy-weights 权重 --out 新目录。先保留 NP-v1 的原生 legacy 对 priority，再固定 legacy 生成配置比较 native 对 WA，共两张独立的 256 对表。每对有终态、零漏配、零未分类差异、零基础设施失败，复跑 8 个种子 0 组逐步相同。原 N5 两种规则各至少一条完整三箱成功。WA 是接线样例，另报能否连续成功，不能用它宣称收益。
- [ ] P 按 NP 的 PB 与 N5 计同版串行、并行 CPU 和 GPU，Q 全部终态与执行步数一致。完整处理序列每小时中位数 ≥同版单世界 2 倍，峰值显存 ≤28 GiB。先测 B 的 P09 串行。成功序列每小时另报，提前失败不得计成功。
- [ ] E 保存每对原值、阶段耗时、资源、赢平负、稳定新增体积、连续箱数、整序列成功、拒绝、邻箱扰动和首分歧。导出一对失败并从快照重跑。 合入前记录操作员复核。

### P11 同一任务的训练与导出

- [ ] 前置 P09。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P11。独立训练适配器复用 P09 的 reset、step、终止和有效动作掩码。以 Isaac Lab 对接同一任务和一个明确选定的学习算法。沿用外部训练仓的模型和优化方法，禁止另写准入或给训练 Actor 真值。可先跑行为克隆作对照，正式 L 必须经过真实物理步。
- [ ] U 同窗训练与评估特征、掩码、ID 一致。无效动作和空掩码不派发，终止与超时分开，缺末状态不算完整回报。拒绝重复布局族进入留出集。保存模型、优化器、随机源、步数和环境恢复点。
- [ ] L 用独立训练族 Ttrain 作 8 世界 PPO 冒烟，固定种子 17，32 步一轮、4 次更新，第二次保存后另起进程恢复到第 4 次。交付 packing-ml train --config 配置 --out 新目录、resume --checkpoint 路径和 P04 导出。每轮有有效动作和非零有效梯度，参数有实际变化，损失有限，计数不重不漏。P05 加载导出件，在 16 个独立校准窗口与训练端贪心结果一致。再跑 P09 两个未参与训练的 F1、F2 起点。单列后端求解器和物理步证明。
- [ ] P B 先测同样动作表 P09 不更新的采样耗时。固定 8 世界，冷编译单列。5 轮各含 32 步采样和一次更新，单轮中位 ≤300 s，显存 ≤28 GiB，另报有效步每秒及模型更新占比。
- [ ] E 数据族清单、数值配置、模型与优化器摘要、训练及恢复记录、GPU 使用和校准对照。仅证明能训练、恢复、加载和评估。 合入前记录操作员复核。

### P12 S20 逐段轨迹复核

- [ ] 前置 P10。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P12。接续 N6，导入生产 S20、工具、关节限制、实际持箱偏置和已认证关节路径。分开报告预置释放、整臂几何和真实控制跟踪。
- [ ] U 按 NP 的 N6 取四个关键姿态，逐链节对照 FK，误差 ≤1 mm、≤0.1°。越限、夹具碰旧箱、持箱碰门框、撤离碰撞、目标不可达五个反例全检出。生产拒绝仍拒绝。
- [ ] L 运行 packing_arm_reference.py 冻结路径，packing-newton verify N6 按 NP 的 16 条规则路径与 F1/F2 正例、五反例复核。另取 P10 的 8 条种子 0 学习分支，保留失败前缀。240 Hz 加原轨迹节点检查，首个差异逐段归因，无未分类项。两条正例通过，未规划不可补路线。
- [ ] P B 测原生产路径导出。两条冻结有效路径各 10 次，载入至落稳记录的 p95 ≤2 倍轨迹时长加 5 s，规划另报。
- [ ] E 保留导出命令、模型与路径摘要、允许接触清单、逐链节误差、最小间隙、拒绝位置及学习端选择关联。

### P13 Newton 控制和吸附反馈

- [ ] 前置 P12。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P13。给 Newton 增加仿真时钟、关节反馈、轨迹控制、吸附、释放和取消端口。分别记录理想吸附与经标定的物理模型。只有仿真命名空间，禁止接真实控制器。
- [ ] U 时间倒退、丢反馈、取消、吸附失败、提前掉箱、重复释放各一次。停止后不得提交下一箱，持箱不明保持停止。复位一个世界不能改变另一个。
- [ ] L 交付 packing_control_reference.py，驱动实际仿真动作端口跑 P12 两条正例。各执行两次，目标、反馈、末态、释放顺序完整，每次仅一次吸附与释放。按控制器原配置逐关节验跟踪和终态限制。再分别注入六种故障，逐个核对终止码和账本。无实测控制器参数的结论仅限模拟。
- [ ] P B 测 P12 同路径开环时长。各轨迹 10 次，从发目标到终态，p95 ≤3 倍轨迹时长加 5 s。仿真时间序列零逆序。
- [ ] E 记录关节参考与反馈、控制参数来源、接触和持箱转换、释放时刻、取消回执、故障注入位置及清理。

### P14 随臂观测和来箱检测

- [ ] 前置 P09 P12。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P14。把模拟 LiDAR 和 RGB-D 挂到实际运动链，用关节及传感器时间产生 TF。沿用真实 D555 拾取处理和 O 积分。保留 event 请求、精确选帧及支撑测量历史。真值仅参与渲染和独立审计。
- [ ] U 错帧、过期 TF、错请求、跨地图代次、丢历史、无回波分别验证。未知不得清空，掩码不得偷用物体标签。静止、运动与释放后逐一检查。
- [ ] L 交付 packing_sensor_reference.py。F0 至 F3 各跑首放前、释放后、返回观察位，F3 两分支。重投同一份传感器数据经原生产入口，逐格状态和来源一致，顶高差 ≤0.1 mm。F1/F2 各至少成功取得一个测量抓取域，重放后采集键与吸附排序相同。F3 保持固定目标一通一堵。现场标定按 N4 留出门另验。
- [ ] P B 测 N4 同视点 LiDAR。每轮各视点 10 帧，发布至 O 可查询的 p95 增量 ≤同版静止 LiDAR 对照 25% 加 0.2 s。每个拾取请求在原配置时限内结束，超时为零。
- [ ] E 传感器、TF、关节、曝光与积分时钟表，观测器和检测器原始回执，逐视点误差和遮挡反例。

### P15 Newton 运行生产整机循环

- [ ] 前置 P06 P13 P14 H3。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P15。把来箱、预摆复位和异常停止接到独立 Newton 适配器。复用 H3 纯状态转移、生产 Prepare、显式 Execute、回看、货物核对与提交。Newton wheel 不导入 ROS 或 Gazebo 驱动，训练单世界不启动整套 ROS。
- [ ] U 重复到箱、过期计划、回看丢失、持箱不明、货物分歧、取消、重启和超时各一次。零重复提交，零分歧后续箱，初始手扫状态不得被清空或计作新增箱。
- [ ] L 交付 packing_cell.py --scenario 清单 --position-ranker 模式 --out 新目录，学习端另加权重。隔离域实际运行 F0、F1、F2 正序种子 0，native 和 P04 的 WA 各 3 条三箱序列。每种模式至少一条完成三箱，另两条必须有完整轨迹和终态或明确任务拒绝。F1 绕旧箱与 F2 叠放至少各有一条完整成功。第二箱确实消费释放后的新图。无启动运动、仿真真值泄漏、基础设施中断或不明状态提交。对照 X 原失败先固定原动作再换排序，未复现单列。
- [ ] P B 记录 Gazebo 同选项单箱阶段时间。固定 P12 两条可行路径，各复核 5 次，整机从轨迹下发至回看完成的中位数 ≤仿真时长 5 倍加 30 s。完整自主周期只报阶段耗时，沿用配置时限。
- [ ] E 逐箱请求、窗口、证书、控制、释放、落稳、观测和账本关联，首分歧与停止帧。保留失败回放命令与进程清理清单。 合入前记录操作员复核。

### P16 合并回归和现场留出核验

- [ ] 前置 P08 P10 P11 P15 G1 H4。在最新 master 核对依赖版本和记录。
- [ ] 文件按表 P16。用最新主线合并态检验训练产物、三种模式、失败回放、批量和整机。只增加集成验收与运行说明。保持 Gazebo 默认后端，单独决策退役。不能修改本轮受测件。
- [ ] U 纯 Humble 与独立研究环境分别干净安装。无权重运行默认路径，替换错误摘要和缺失输入各拒绝一次。复查 P07 的事件拾取与地图归属、H3 故障序列和 H4 现场依赖摘要。新工作树复跑 P01、P03、P05 负例。
- [ ] L 先按 NP I1 完成原三端复核。另固定 P11 种子 17 第 4 次更新的导出权重，在同一 M 重跑 P10 的 native 对 learned、P12 对应路径、P15 两模式整机、Z 的默认三箱和 event 学习三箱各一次。Z 按原 THREE_BOX_PASS、零跳过、物理和地图审计通过验收。H4 四个决策点只离线重排，现场字节变化按原验收重新申请对应场景。不得把旧实机轨迹当成新模型实机成绩。
- [ ] P B 先测集成前主线。按 P10 复测，M 同版结果一致，吞吐较合前通过的同输入版本下降 ≤10%，显存 ≤28 GiB。默认入口 P0 和 P06 的原生开销同时达标。
- [ ] E 操作员核对按场景汇总的能力、版本、差异、未评和回退。保留独立安装与卸掉研究依赖后生产仍可启动的证据。 合入前记录操作员复核。

## 结果如何解释

固定输入重判、固定指令重演、策略改动后的闭环必须分开。没有动作前历史就回到能恢复的稳定前缀，不能补写未知物性。先让原版重现同一阶段与首因，再让新版在同预算下通过该阶段，并完成下一箱或原序列终点，无新增违规，才可写“此例在本验证层级改善”。中断、复现失败和证据不齐均列在总表里。

Q 每一对报告学习减规则的稳定新增体积、连续箱数差、完整成功的赢平负、首个不同动作、首个不同后果和每小时处理量。按四布局和两顺序等权，八组各保留 32 对。每组须完整，少于 256 对不下整体结论。功能门验证平台能比较，独立留出收益仍需冻结模型选择、分组和统计假设。WA/WB、训练见过的案例、旧分支性能和现场未复现的案例都不能用于声称实机收益。

## 依据

- [架构与离线案例](../../docs/agents/eng/2026-12-12_2244_np-policy-and-failure-replay.md)、[旧分支实际覆盖](../../docs/agents/eng/2026-12-12_1801_np-offline-execution.md)、[已确认 H3 边界](../../docs/agents/eng/2026-12-12_1627_np-cycle-interface.md)
- [生产编排](../../docs/architecture/production_orchestration.md)、[放置约束](../../docs/architecture/placement.md)、[拾取和录制](../../docs/architecture/pickup_recording.md)、[验证规则](../../docs/architecture/validation.md)、[失败取证](../../.cursor/rules/debug-evidence.mdc)
- [搜索配置](../../src/luggage_planning/luggage_planning/joint_operation/search_configuration.py)、[Gazebo 解析](../../src/luggage_gazebo/luggage_gazebo/operation_launch.py)、[实机入口](../../src/luggage_planning/launch/hardware_packing.launch.py)
