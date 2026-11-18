# 2026-11-18 -- 重构后 O/RGB-D 验收，Claude 只测不改

## 目标和授权边界

用户要求：按重构检查点生成验收计划，派发给 Claude；**Claude 不得修改源代码，
只记录指标和可疑错误**。保持当前构建、安装、依赖部署方式；不做模块拆分或行为优化。

本轮评估生产 O/RGB-D 路线，从源码/安装一致性到三箱完整仿真。G、Livox、Atlas
独立重新认证、真实机械臂、十箱及容量收益不在本轮；三箱结果复核后再决定后续实验。
现有 Atlas 的模型身份和运行准入仍需检查，但不扩展为 Atlas 质量认证。

允许操作：阅读；按现有脚本构建生成物；运行现有测试和明确授权的一次三箱仿真；
使用已有采集开关；写入本任务 evidence、验收报告、角色记录和线程回复。
允许在 evidence 内保存纯采集/统计脚本，必须归档并记录 hash，不能注入或替换产品行为。

禁止修改或绕过 `src/`、运行脚本、测试、配置、IDL、模型、依赖、判定器和阈值；
禁止手工修 install、创建临时链接/overlay、自动重试到通过、切换旧路线、补造观测或候选。
即使是明显的夹具/启动/采集缺陷，也仅记录，交回维护者修复；本任务不承担修复。
这条用户限制优先于通用工作流中“修复并复测”的默认要求。

## 身份、负责人和不可变计划

- parent: `POST-REFACTOR-ACCEPTANCE-20261118`
- subtask: `O-RGBD-INTEGRATION`
- generation: 1
- owner: `test / claude / glm-5.3`，CLI 按实际使用记录。
- base_revision: `e0fd763b3a2f2f77b4dded9489d7f08646870ac3`
- 计划精确版本：包含本文件的 Git 提交，由派发线程的 `plan_revision` 固定；不得填写分支或 HEAD。
- `claude/glm-5.3` 是当前项目登记的 Claude 路由，不推定为其他 Claude 模型。
  若实际 worker 身份不同，先回复接收差异，由 reviews 改派，不能冒名 claim。

| 单元 | 负责人 | 依赖 | 基线 | 范围 | 判定及必需测试 | 提交证据 |
|---|---|---|---|---|---|---|
| O-RGBD-INTEGRATION | claude/glm-5.3 | none | e0fd763b3a2f2f77b4dded9489d7f08646870ac3 | CP0–CP7，只测不改 | 下列矩阵、命令和 dump 矩阵 | 仅报告/evidence/角色记录提交；不得包含受测文件改动 |

已知输入：当前生产安装检查 261 项中 252 通过，9 项 `SOURCE_INSTALL_MISMATCH`。
这不是缺少安装规则的证明，也不能当作重构版本已经运行。
原记录：`docs/status/evidence/install_boundary_audit/20261118/check_install.json`。
历史三箱基线是 `call_route_consolidation/20261116/three_box02/`，仅供描述性对照。

## CP0：先冻结当前真实输入

1. 读取 AGENTS 索引、验收/几何/地图/编排架构、sim-lifecycle 和 debug-evidence。
   用派发线程中的命令 claim；检查唯一 Gazebo 槽和已有原生测试节点，不停止别人的进程。
2. 建立新的 `docs/status/evidence/post_refactor_acceptance/20261118/<attempt>/`，
   以下命令中的 `A` 指该绝对路径。目录已有则另建，禁止覆盖；写明实际命令和退出码。
3. 在执行任何测试前记录：Git HEAD、完整 dirty 路径及数量、tracked/untracked/删除状态，
   ROS/Python/colcon 版本、GPU/驱动、CPU/内存/磁盘、环境及实际导入路径。
   当前工作区有其他任务的改动，不能 reset、stash、清理、提交或替别人补修。
4. 归档受测包依赖闭包的实际文件，包括 dirty/untracked 文件、链接目标、缺失文件清单；
   同时归档本次使用的测试、`scripts/production/`、stop 脚本及其他实际工具输入。
   写每文件 SHA-256、归档 SHA-256 和树清单，不以 HEAD 替代 dirty 文件内容。
   若当前 HEAD 比基线新，先检查基线以来只增加本次计划/协调/报告等非运行内容；
   若另有运行修改，停止并请求新一代计划绑定新输入。
5. 每个 CP 前后比较保护集合：`src/`（含测试/配置/IDL/资源）及使用的运行/构建/判定脚本。
   **新增、删除、内容或链接变化数必须为 0**。排除构建器正常生成的独立 build/install/log
   和 evidence；任何并发源码漂移即中止资格结论，记录首个发生区间。

## 检查点、指标和判定

| CP | 工作负载与样本数 | 必须观察的指标与门槛 | 未满足时 |
|---|---|---|---|
| CP0 身份/环境 | 当前工作区 1 次冻结；每 CP 前后核对 | 归档可读、SHA 完整、运行输入漂移 0；无外来仿真或同域原生 owner 冲突 | queued 或 blocked；后续 not_evaluated |
| CP1 构建/安装 | 现有生产 build 1 次，安装检查及下列补充只读核对各 1 次 | build 退出 0、manifest.passed=true、concurrent_changes=[]；安装检查全部 passed、0 失败，当前检查集应至少覆盖已知 261 项；实际导入及可执行文件在 install-production；本轮运行文件逐字节一致、12 个已退役 IDL 无旧生成导出 | 停止后续原生/仿真；保留编译/导入/差异证据，不手修 |
| CP2 离线边界 | 下列固定测试文件各 1 次，先 collect 再执行 | 收集集非空、JUnit 用例集合与收集集一致、fail/error/skip 均为 0；健康及拒绝用例均实际执行，逐用例保留 verdict | fail；可继续独立只读离线检查，不进入正式仿真 |
| CP3 O 原生边界 | 现有 observer-native 文件 1 次 | 所有收集用例执行且通过，0 skip；实际 O owner 与 native 后端请求/响应可关联；内容复用、变化重验、失效拒绝遵循现有断言 | fail 或依赖不足 not_evaluated；不改 fixture/超时 |
| CP4 全局诊断 | frame baseline/migration 各 1 次；静态调用清单 1 次；launch show-args 各 1 次 | 分列真实退出码/规则/缺失项；show-args 退出 0 且无节点/动作；静态清单不冒充实际调用 | 全局 frame gate 已知可能有历史输入问题，照实列 unresolved，禁止报“全局全绿” |
| CP5 启动预演/采集健康 | 非计分、无 --start 的完整模型启动 1 次 | STARTUP_READY、零装箱执行、选中 O+RGB-D、owner 各唯一、完整模型身份一致、非空传感器证据、teardown 无残留；capture_complete=true，关键输入可关联 | 停止；本任务不修复/盲重跑；正式样本 not_evaluated |
| CP6 三箱完整链 | 固定 carryon×3，1 个新世界、1 次正式运行 | runner 与 driver 均 THREE_BOX_PASS、退出 0；逐箱检测→请求→候选→计划→执行→释放/放后观测可关联，3/3 完成；每箱既有 native/支撑/包络/来源准入和最终放后验证均有正向通过记录，无身份串箱或非法执行；采集完整、无残留 | fail/incomplete，保存首次失败；不再执行同案例以覆盖结果 |
| CP7 汇总/复核 | 全部 CP 的 1 份汇总 | 每项有 pass/fail/not_evaluated、样本数、理由、证据、身份；源码改动 0；可疑错误与已证实错误分列 | 缺项不能判通过；交回用户复核 |

CP4 不作为 O 局部链证据的静默替代，也不因历史诊断失败自动宣布 O 不可用：若失败
涉及本轮实际受测路径的几何/身份/执行契约，停止 CP5/6；若明确仅是未使用旧入口或
缺失历史证明，则保留 unresolved 后可继续局部 O 运行，但整体报告必须 `incomplete`。
无法直接判断影响范围时按 not_evaluated 停止，不能凭猜测豁免。

CP2 固定文件集（命令中的 `TEST_FILES` 按此顺序展开；不得自行排除失败项）：

```text
src/luggage_mapping/test
src/luggage_planning/test/test_standalone_planning.py
src/luggage_planning/test/test_runtime_constraint_reuse.py
src/luggage_perception/test/test_grid_g_snapshot_port.py
src/luggage_planning/test/test_module_layout_paths.py
src/luggage_planning/test/test_hardware_packing_launch.py
src/luggage_planning/test/test_hardware_pick_launch.py
src/luggage_planning/test/test_map_owner_launch.py
src/luggage_planning/test/test_joint_operation_execution.py
src/luggage_gazebo/test/test_operation_launch.py
src/luggage_description/test/test_container_geometry.py
src/luggage_description/test/test_frame_contracts.py
src/luggage_planning/test/test_frame_migration_messages.py
scripts/test_retired_wire_tools.py
```

前四组是本轮改名的原 259 项范围；测试收集和实际用例身份需单列核对，不能仅凭总数。
CP2 的 G 适配器/选择器 fixture 只证明该离线接口，不构成 G/Livox 运行重新验收。
原生 fixture 是六轴合成机器人及合成观测，不是 S20/完整场景资格；CP6 才覆盖完整模型。

CP1 补充只读核对（可在 evidence 保存统计脚本，不修改原检查器）：

- 实际 import `luggage_mapping.source/snapshot/observer/grid_g`、
  `luggage_planning.standalone.context`、`luggage_planning.joint_operation.runtime_ports`，
  逐一保存解析路径与 hash；与当前源文件字节相同。检查
  `placement_planner_node.py` 的安装副本字节。调用两个新比较 API 的既有健康/失配
  用例在 CP2 中验证；不能只搜索函数名证明行为。
- 已删除类型清单固定为 `EvaluateCargoViews`、`OrchestratorStep`、`GoToJointValues`、
  `AimCameraAtContainer`、`ValidateMotionSequence`、`PickupReady`、`InspectContainer`、
  `VerifyPlacedBox`、`GetNextSlot`、`PlanNextCargoView`、`OperatorPrompt`、`LoadTaskStatus`。
  检查实际安装 `luggage_msgs` 的对应 msg/srv/action Python 导出、生成模块和 share
  定义均不存在；保存每项查找结果。保留的 V2 通过 CP2 的真实 CDR 往返测试。
  不将尚保留的 v1 Build/Select 定义误列为已删除，不删除任何旧生成物来使检查变绿。
- 若增量构建留下已退役 IDL 或旧文件，报告 `STALE_INSTALL_ARTIFACT` 并停止；
  这是本轮可能检出的部署问题，不能跳过检查、改用另一个 install 或自行清理重建。

## 实际执行命令与顺序

以下是顺序程序，所有 stdout/stderr、argv、起止单调时间与退出码写到 A；变量用绝对路径。
先 `mkdir -p "$A/offline" "$A/native" "$A/diagnostics"`；`TEST_FILES` 是上表组成的 Bash 数组。
所有命令在工作区根运行；生产命令经现有 `run.sh`，不得注入源码 PYTHONPATH。
只有明确名为 `test_source.py` 的离线/fixture 测试允许它现有的源码覆盖，报告必须标记。

```bash
scripts/production/build.sh --evidence "$A/build"
scripts/production/run.sh python3 scripts/production/check_install.py --output "$A/install.json"

scripts/production/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python3 scripts/production/test_source.py --collect-only -q "${TEST_FILES[@]}" \
  -o cache_dir="$A/offline/collect-cache"
scripts/production/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python3 scripts/production/test_source.py -q "${TEST_FILES[@]}" \
  --basetemp="$A/offline/cases" --junitxml="$A/offline/junit.xml" \
  -o cache_dir="$A/offline/pytest-cache"
```

CP3：确认 domain 175 无外来节点；后端路径固定为
`$PWD/install-production/luggage_planning/lib/luggage_planning/` 下的
`grasp_local_check_node`、`snapshot_joint_path_node`、`validate_route_node`。
通过 `run.sh env` 分别设置 `JOINT_NATIVE_ENDPOINT_EXECUTABLE`、
`JOINT_NATIVE_CONNECTOR_EXECUTABLE`、`JOINT_NATIVE_CERTIFIER_EXECUTABLE`，并设置
`JOINT_ENDPOINT_EVIDENCE_DIR="$A/native/owner"`。
按 CP2 相同方法 collect 和执行
`src/luggage_planning/test/test_joint_operation_observer_native.py`，JUnit/basetemp/cache
分别放 `$A/native/` 下；收集与执行都需上述环境变量，不能接受 skip 当通过。
fixture 会启动真实原生/O 进程，禁止同时运行别的原生测试/仿真；退出后核对所启动 PID 已结束。

```bash
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode baseline --output "$A/frame-baseline"
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode migration --output "$A/frame-migration"
python3 scripts/joint_plan/audit_call_routes.py --output "$A/diagnostics/call_routes.json"
scripts/production/run.sh ros2 launch luggage_planning hardware_packing.launch.py --show-args
scripts/production/run.sh ros2 launch luggage_planning hardware_pick.launch.py --show-args
scripts/production/run.sh ros2 launch luggage_planning joint_operation_prepare.launch.py --show-args
```

CP5/6 使用 **当前安装**的 `luggage_gazebo/share/luggage_gazebo/config/joint_operation.profile.yaml`，
通过 ament 获取绝对路径为 `PROFILE`；归档内容/hash，核对其与本次构建源码一致。
固定 joint_operation、observer、rgbd、ogre、无 GUI/RViz、2cm O 分辨率、carryon、
yaw=0/xy jitter=0，三箱从同一新世界依次产生；不把未来序列交给在线策略。
不得修改 profile 的 600s 执行预算、8 次刷新、最多三个放后视角或任何碰撞/释放/支撑参数。
安装 profile 与上述声明不一致则停止并记录，不通过 CLI 临时改策略。

`DEPS` 固定为历史三箱实际使用且当前仍存在的
`/home/adamliao/.cache/elfin-semantic/20261112-operation-g1`；验证并归档 DEPLOYED.json、
权重/依赖清单及其身份。不存在或不可校验则 blocked，不部署或改用另一个依赖目录。

```bash
scripts/production/run.sh python3 scripts/production/simulation.py \
  --evidence "$A/startup01" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" \
  --profile-config "$PROFILE" --domain 7 --occupancy-backend observer --observation-sources rgbd \
  --capture-suction-inputs

scripts/production/run.sh python3 scripts/production/simulation.py \
  --evidence "$A/three_box01" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" \
  --profile-config "$PROFILE" --domain 7 --occupancy-backend observer --observation-sources rgbd \
  --capture-suction-inputs --start --three-box --failure-hold-s 25 --prepick-replans 0
```

CP5 必须先完成和清场，再运行 CP6。预演没有 selected pickup 时，精确吸取输入审计
`NOT_EVALUATED` 可以符合该阶段的工作负载，但不能缺传感器/TF/地图/readiness 证据；
CP6 三个实际 selected pickup 均须有对应输入。已有 runner 的 startup-admission 必须通过。
若需要现场 ROS 端点 census，可在预演运行期间只读执行 `ros2 node list`、
`ros2 service list -t`、`ros2 action list -t`，归档结果；不得发服务/action 测试动作。

启动前失败不消耗三箱产品样本；记录发生次数/耗时。本任务预演最多 1 次、构建最多
1 次、正式案例最多 1 次；这不是让 Claude 自行修复后循环运行的预算。
工具内现有 readiness/刷新/运动预算照常，不得额外加自动重试。
build 使用原脚本 1800s 上限；原生 CP 上限 1200s，CP2 上限 1200s；预演整段上限
600s，三箱整段上限 3600s（含采集/清场），是资源停止条件，不是新生产 SLA。
达到上限先保存证据，再通过现有 owner teardown 停止；不能用外层 timeout 留下孤儿节点。

## 必须记录的指标和聚合

- 功能：每箱 box/generation、观测/acquisition、请求、候选、抓取几何 digest、地图
  epoch/revision/content、模型/场景、plan/action 身份；各阶段结果、释放和放后确认。
- 候选：按底层/上层、深区、朝向记录生成/准入/保留/尝试/采用；几何、未知、支撑、
  包络、排序、预算、IK、局部/整链失败分列。候选与分支分开；缺记录为无法判定，
  未尝试不记不可达。第三箱明确底层是否生成/被拒/未搜索/失败/未尝试即采用上层。
- 质量：实际完成装入数、首次堆叠箱号、已有证据可计算的底层利用率/占据率、支撑、
  间隙及落点；写公式、分母、坐标系、名义或实测来源。缺少必要观测则 not_evaluated，
  不用目标位姿填补真实占据，不把未观测区域当空闲。保留现有阈值，不新增 60%/3cm/0.85。
- 时间：启动、初始化；逐箱准备、执行、返回抓取区、验收采集；准备内地图/候选/IK/
  局部/全局/再认证，执行内运动/吸放等待/观测/收敛/重试。时间区间取并集避免并发重复
  累加；未归属时间单列。第三箱单列执行耗时，不套用历史约 453s 作阈值。
- 资源/采集：CPU/GPU/内存、证据字节、首末时间、丢帧/队列、采集/归档耗时、退出和残留。
- 停止原因分列观测不足、搜索预算耗尽、执行故障、限定搜索范围内无可行位置、
  达到箱数上限，以及前置构建/环境/证据阻断；均不能自动报告为 ULD 已满。

每箱只运行一次；报告三个原始值、min/median/max 和样本数，n<20 不报告 P95。
3/3 是本次三箱完成性的 AND，要求本样本全部完成，**不编码可接受的总体单箱成功率**，
也不能区分例如 95% 与 99% 的系统可靠性；不设连续成功率门槛，不报告可靠性提升。
密度、时延仅描述性测量；没有用户冻结的新性能数值门槛。不与不同 profile/采集开关的
历史耗时做因果比较。长序列未运行，容量收益 not_evaluated。

全项 pass 才写 `PASS_SCOPED_O_RGBD_THREE_BOX`；已有实际失败写 fail；前置阻断或证据
不足写 incomplete/not_evaluated。报告完成不等于产品通过；失败不得调用 passing close。

## 证据、采集健康与停止

统一路径为 A；T0 包含版本、dirty 内容、命令、环境、workload/实际生成参数、时钟域、
起止时间、结论、缺失项、文件清单/hash、capture_complete/replay_possible 和 teardown。
沿用现有 trace/ROS CDR/JSON/NPZ/rosbag/selected-input capture，不能修改 IDL/采集器。

| 边界 | T1 常开 | 触发 | T2 内容 | 前/后窗口 | 格式/预算及保留 | 检查方式 |
|---|---|---|---|---|---|---|
| 构建/导入/IDL/资源 | 构建与安装日志、源/产物 hash、导入路径 | 非零/差异/缺文件 | 原始输入归档、完整失败日志、具体路径及 hash | 本命令起止 | 文本/JSON/tar；2 GiB/CP，超出不截断关键输入，记录容量阻断 | 读取 manifest、install.json；对 archive 做 sha256sum |
| 离线/原生端口 | collected IDs、JUnit、owner/RPC 身份、时间 | 失败/error/skip/进程退出 | basetemp、fixture 模型/场景/O 配置、请求/响应 CDR、进程日志/二进制 hash | 失败用例从输入到结果；保留其 fixture 初始化 | XML/JSON/CDR/tar；4 GiB/CP | JUnit 逐用例核对；按 manifest 类型反序列化 CDR，不发回 live 服务 |
| 传感/TF/分割/几何/发布 | acquisition/generation/stamp、状态/丢弃/队列、计时 | 缺观测/不匹配/超时/异常 | raw RGB/depth/camera info/TF、mask/cloud、精确 selected 输入、domain/检测和诊断 | 精确选中 acquisition 全保留；512 MiB ring 的实际首末戳，失败触发前已有窗口至现有 25s hold 内 flush | 现有 rosbag+NPZ+JSON/CDR；合计每次 live 32 GiB | ros2 bag info；读取 selected-input audit 和传感器 diagnostics；不足窗口记 missing |
| 候选/地图/IK/连接/轨迹 | request/candidate/branch、source/model、阶段原因/时间 | 预算/拒绝/IK/路径失败/崩溃 | O lease/网格、G 几何、目标、关节/seed、scene/ACM、native 请求/响应/候选去向、采用轨迹 | 该候选/分支的请求→结果全段；缺上游证据不得推断原因 | 既有 JSON/CDR/NPZ，计入 32 GiB/live；不要求每次内部迭代 | 按请求/分支/地图 ID join，检查原始 stage 文件；无记录为无法判定 |
| 执行/吸放/commit/放后观测 | action goal/result、事件屏障、反馈、物理/地图结果 | 非成功/错身份/非法状态/失稳/采集失败 | trajectory、实际关节、attach/vacuum/release、放后观测、错误与最终状态 | action goal→result 事件全段；传感器为上述有界 ring；post 为现有 hold/flush 结束 | JSON/CDR/rosbag，计入 32 GiB/live | runner/driver/action 三方结果核对，实际观测与名义目标分列 |

实际 ring 时长随流量而变，不伪称固定秒数：预演测出其首末戳、最大实际观测/TF join
延迟，并记录是否覆盖该延迟；不足则采集健康不通过。规划/执行的长段由事件边界文件
保留，不要求 512 MiB bag 覆盖整段。已有 selected-input 捕获必须提供精确输入，
仅有 bag 话题名不算覆盖。没有被触发的失败分支只报告未覆盖。

总保留上限 96 GiB；执行前可用磁盘至少 100 GiB。压缩归档校验后才可删本任务冗余
副本，原始失败、历史证据和别人的文件不删；不因预算静默截断 replay-critical 数据。
采集开销尚无可靠先验，启动预演测量归档/flush 时间和字节；正式运行明确标为带诊断
采集，**不用于无采集生产时延资格**。若不可观测或预算不足，停止并列缺失项。

失败时先保存并验证当前边界数据/manifest，再按 owner 做 teardown；安全紧急停止时优先
停止并记录无法保存的内容。仅停止本任务进程；不使用宽泛 pkill。缺采集、源码漂移、
外来仿真冲突、依赖不完整均停止；不能为补证据修改源码或再花一次正式案例。
T3 仅记录建议，不在本任务启动新增内部 instrumentation。

## 交付、可疑错误与收口

交付 `REPORT.md`、`summary.json`、逐箱指标 CSV/JSON、问题清单、输入/命令/产物清单及
原始证据，均放 A；报告索引可写 `docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md`。
逐箱可视化仅从现有保存数据生成；数据不足明确不生成，不能用预测图冒充实测。
每个问题记录：首个异常边界、箱/候选/分支/地图身份、原始预期与实际、时间、证据、
影响范围、观测事实/源码机制/假设、竞争解释、是否可离线重放及下一步建议；不擅自修复。

写 test 角色记录和线程 Result。仅本范围全部门槛通过才可用 `agent_complete.sh --outcome pass`，
revision 指仅含报告/证据的真实提交；失败或 not_evaluated 用 `--outcome blocked` 留待复核，
说明“验收执行完成，产品未通过/未评估”。不要为了关闭邮箱把失败标成 pass。
派发是文件异步队列；过期的 Claude RUNTIME 行不证明已启动。由 Claude 实际 claim 证明接收。

## Pointers

- `docs/architecture/README.md`
- `docs/architecture/validation.md`
- `.cursor/rules/sim-lifecycle.mdc`
- `.cursor/rules/debug-evidence.mdc`
- `scripts/production/README.md`
- `docs/status/reviews/MAP_COMPARISON_STATE_REVIEW_20261118.md`
- `docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md`
- `docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md`
- `docs/status/evidence/install_boundary_audit/20261118/audit.json`
- `docs/status/evidence/call_route_consolidation/20261116/three_box02/manifest.json`
