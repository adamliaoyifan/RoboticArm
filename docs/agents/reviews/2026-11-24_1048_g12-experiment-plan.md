# 2026-11-24 -- G12 P1-P3 experiment plan and dispatch prerequisites

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Q-20261124-1 已审阅。本轮目标是独立验证 P1-P3 的默认行为、证据/预算机制与 P1 单箱 live 接线，不探索装箱容量，也不宣称已经恢复 original3。原提案方向可用，但尚非可直接执行的 live 合同。先由工程完成身份、配置与取证前置，再冻结并交给 Claude 只读评测。本次只制定计划，不改产品、不启动 Gazebo、不消耗计分预算、不重判历史结果。

输入：实现 `3aa606dc696d875cc4fd48d4b0bd898ff9da120b`，当前基线 `35b33a92d7e95a8bde11a35a9bf44993e5345400`。原计划 SHA-256 `96cad6d3bce7619b7d9b37117f2cc2dfbecb314fc138e0d8044d825f17bce584` 保持不变；本文是评审后的执行设计，不原地修改原请求。

## Findings

1. 身份缺口成立：`frame_contracts.py` 安装/工作树 SHA-256 为 `c282d410…`，提交内文件内容为 `0ee21dbb…`；未跟踪 native-cycle 测试也进入过构建源清单。不能把现有工作树直接称为已冻结提交。两个前缀不是 Git blob ID。
2. “配置中没有开关”只验证配置文字。默认关闭行为要用相同输入对照省略配置与显式 jobs=0，比较结果与副作用；不宣称与旧 g11 二进制/CDR 逐字节相同。
3. 优先级应写为 `structure > sensor > verified-empty > unknown`；结构最后覆盖，且不作为货物支撑/传感器覆盖。原文 `sensor > verified-empty > structure` 的写法会误导。
4. `$OBSERVER_CORE_CLI` 是临时/回放边界，不能替代 ROS owner 的 durable journal。flock、写盘故障、崩溃重启用真实文件实现和安装态 owner；只测 helper 不算走到真实消费者。
5. 原请求只给 jobs/motions/budget，不足以构成 recovery 配置。还需完整 sampling、association_policy、information_sample_shape、max_ik_seeds；测试 fixture 的关联策略标注为非标定，不可直接当成 live 依据。
6. 当前 rehearsal CLI 没有 `--pickup-recovery-config`，启动排演也不执行 P1。不得添加不存在的参数、声称 startup ready 证明恢复运动。配置消费、目标/守卫接线先做离线/原生边界实验。
7. 单箱可能完全不触发 P1。无合格 need 时，P1 live 必须 not_evaluated；成功装入一箱也不能替代 P1 机制采样。
8. “任意执行期拒绝翻转都算同一回归”过宽。相同有效输入/场景下认证自相矛盾、准备期漏消费已有障碍属于一致性缺陷；真实地图新增障碍导致 fail-closed 则是正确安全反应，但产品仍未通过。无可比输入时不判根因。
9. 原计划里的两个测试路径需更正：`src/luggage_perception/test/test_cargo_empty_initialization.py`、`src/luggage_planning/test/test_observer_initial_source.py`。独立探针必须保存脚本和逐案结果，不能再次只交汇总数字。

## Objectives and acceptance

| Objective | 可计算的 Key results | 未采到所需证据时 |
|---|---|---|
| O0 受测身份可复现 | 受测源逐文件等于工程确认的提交/显式输入；15 包 build exit 0、concurrent_changes=[]；install 检查 failures=[]；保护集跑前/后零漂移；新 IDL 与解码环境登记齐全 | identity_blocked，不开 live |
| O1 默认关闭行为保持 | 原 455 个 case ID 集合精确覆盖且全通过，无 skip；新增所有者修复测试另列；省略/显式关闭的结果与外部副作用一致；不产生恢复运动或 prior 授权 | default_off=not_evaluated/fail，不能靠数量补齐 |
| O2 合同机制成立 | 下列 36 个具名实验组全部有明确预期、保存脚本/输入/输出，健康与拒绝控制均符合；所有新增子用例逐个计数 | mechanism=not_evaluated/fail，不进 live |
| O3 P1 单箱边界可验证 | 1 个固定 coverage1，整场新世界；总运动与共享 deadline 符合冻结配置；触发时保存完整 need→运动→观测→新检测/Prepare 谱系 | 无 need 或未调度运动，p1_live=not_evaluated |
| O4 单箱产品判定 | completed_boxes 恰为 1 且官方 outcome=FULL_CYCLE_PASS、采集完整、无残留 | 保留 FAIL/INCOMPLETE，不能由机制通过代替 |

离线聚合是有限确定性用例的 AND；单箱只是 1 个功能样本。此计划没有总体成功率目标，也不能用 1/1 区分高可靠系统与偶然成功系统。容量、密度、性能改善、可靠性与部署先验收益均不在本轮结论中。

## Subtasks

| ID | Owner | 前置 | 交付与执行界限 | 状态 |
|---|---|---|---|---|
| E0 身份与前置修复 | eng / codex / gpt-6 | 本评审设计 | 下面 E0 清单、独立代码提交、构建安装回执、完整配置、冻结生成工件；不做计分 live | 待形成 runnable 工程任务 |
| T1 默认行为与离线回归 | test / claude / glm-5.3 | E0 的实际提交与精确测试清单 | 安装态 455 原用例 + 新增所有者测试 + 当前 native CTest；无修改受测实现 | 待 E0 冻结 |
| T2 机制对抗与安装态原生集成 | 同上 | T1 | 36 组、最多 512 个新增显式 ROS RPC 与 128 次新增 CLI/进程调用；不含已有回归内部调用，不跑百万点扫描 | 待 E0 冻结 |
| T3 启动排演与单箱 | 同上 | T1/T2、采集健康、独立 live 派发 | 非计分启动 600s+清理90s；计分 coverage1 恰一次，不重试 | dispatch_ready=no |
| T4 实际部署先验 | 后续工程/评测任务 | 权威 CAD/测量、当前 survey、身份与不确定度 | 独立新冻结；不能以合成 fixture 通过代替 | not_evaluated |

本表是方案，不是 mailbox runnable 派发。正式 task 要有具体 base/plan 完整提交号、generation、前置证据和 exact argv，方可改为 dispatch_ready=yes。当前 Q 行保持 open，直到请求中的正式评审/派发工作有对应结果。

## E0: engineering prerequisites

- 建议保留 `initial_empty` 的有意语义，但工程先审计 producer→native surface→bridge→validate_surface→placement 消费链，并补行为控制后独立提交。至少覆盖 free+floor 合法、occupied 冒用拒绝、free 非 floor 拒绝、unknown 无值、sensor/verified_geometry 原行为。若链上证据不成立，记录原因后改方案，不能由评测方猜测并提交。
- native-cycle 未跟踪测试本代先不纳入认证集合（原455集合不含它）；在隔离受测源中排除，保留用户原文件，不删除原工作树文件。如后续需要纳入，由工程单独审查、提交、显式设置 native executable 并生成新测试集合/冻结；不允许它作为无主脏内容进入本代冻结。其合成执行器不代表真实物理执行。
- 构建使用确定的、无未归属产品文件的源快照；不要求清理整个共享工作区的历史 docs。保护范围是产品/安装/执行脚本/输入，不把他人的历史文档编辑混成产品漂移。
- 构建回执记录有效 15 包闭包、源前后哈希、真正安装库、控制器有效参数、Python import 前缀。安装检查必须 failures=[]；条目数由新清单决定，不机械照抄291。注册变更的 OperationMapSourceV2、SnapshotIdentity、ReadSurface 和其他新增消息/服务；旧 CDR 只能用其归档 IDL 解码。
- 将现有 profile 的精确字节复制到 g12 freeze。g11 已归档 profile SHA-256 为 `6c005a9c81e99f1e64e8caf62aa67819a1e3270d6bde5af231cf6c3cd2fa649c`；其 runtime 文本是 rgbd，但 g11 CLI 显式覆盖为 rgbd_lidar。G12 显式固定 `observer / rgbd_lidar / observed-only`，检查最终 launch receipt，而不是只看 YAML。
- 生成并审查完整 `pickup_view_recovery_v1`。本轮保持提案的 `max_container_view_jobs=2`、`max_extra_view_motions=4`。总恢复 deadline 覆盖两次出/回、观测和新准备，不能仅按相机运动时间估算。`total_recovery_budget_s`、其余采样/关联字段必须由工程给出有来源的实际配置，在派发前冻结，Claude 不得现场补值。当前请求缺这些输入，因此 T3 仍不可发射。0-job 对照保持同一其余配置和总预算，只关闭容器任务。
- 保存配置解析正/负控制及完整 settings dump；sampling 不可使用未经声明的默认值；关联策略需现有批准来源或工程采集资格化。不得把 `constructed-16x16-fixture-only; not sensor calibration` 改个标签当真实依据。缺件不自动变成放宽阈值的理由。
- 保存测试集合与命令：复用原 collected_cases.json 的455个身份，新增集合单列，先 --collect-only 再冻结 exact set；排除那1个依赖旧 CDR 的历史可选用例，并显式记为 excluded，不算 pass/skip。新 owner 程序和扩展探针工件也在冻结中；只允许 evidence 输出、journal 运行状态和控制文件按声明变化。
- 采集前置审查：P1 任意失败能否保存完整 Need（最多4个、每个65536 keys）、前后 volume/source、准确地图格与输入场景、选视角/IK、MoveGroup goal/result、实际 motion/counter、monotonic deadline、重检测及 Prepare 请求响应。缺任一必要项先补工程采集，再冻结，不能用下一次计分当定位探针。

## T1/T2: fixed experiment matrix

每组的变体在执行前列入 `probe_matrix.json`：case_id、fixture SHA、实际入口、具名预期、命令、退出码语义、原始工件。每个变体执行一次；探针 bug 与产品 bug 分开，修探针须保存失败并退回工程/派发侧重冻结，Claude不得自改预期、保护哈希或续用旧合同。失败尝试也计入本阶段调用上限。所有允许 source fixture 的运行明确标注，不混称 installed product import。

| 组 | 必做实验（数字对应独立具名组） | 判据与真实入口 |
|---|---|---|
| P1-01…04 | unknown+occupied 不产生 need；unknown-only 可产生 need 的正控；缺身份拒绝；65536/65537 与4/5 needs边界 | 实际 admission→trace→needs_from_attempt；缺身份可显式报错，但不得运动，不能只断言“无 need”掩盖解析异常 |
| P1-05…08 | probe 不改网格；错 task/持箱拒绝；守卫拒绝仍耗预约；deadline/4-motion 与嵌套 pickup 预算不续 | 实际恢复策略及 ObservedPickupPreparation 适配器；外部调用/计数符合，不能数 RPC 当实际运动 |
| P1-09…12 | ROI unknown→free/occupied；无关更新/时间戳未增无 gain；epoch/config/authority 变更失效；成功观察后 fresh detect/map/Prepare | 两个 gain 时间字段须都前进；occupied 是信息增益而非可放证明；旧证书不能复活 |
| P2-01…04 | 合法局部授权正控；不确定度完整格侵蚀；错 instance/hull/model/scene/calibration/source/time 拒绝；sensor占据保留 | 原生 owner事务→ReadCells/ReadSurface→真实 Python reader与placement消费；授权不增加观测 counters |
| P2-05…08 | 同ID幂等/冲突；局部撤销与同epoch重放；expiry/clock rollback；全空初始化混用拒绝 | 实际 owner状态和地图身份；局部撤销保留不相交格，不能把全拒当通过 |
| P2-09…12 | 真 journal flock；真实写盘失败；确认写入后进程结束/新owner导入；checkpoint restore | 用真实文件/IO和安装态 ROS owner。root下 chmod 不算可靠拒写控制；使用明确失败路径/受控IO故障。新owner仅 tombstone，无 active free，重放旧ID拒绝 |
| P3-01…04 | 肋在凸 hull 内但为障碍；旋转/ABS高度；uncertainty只施加一次；错SHA/缺文件/错网格/错model拒启动 | 纯投影控制 + 原生配置加载；设置来源合成，不冒充部署 CAD |
| P3-05…08 | sensor miss不清结构；verified-empty不清结构；结构不入top/support/sensor_known；同一投影进入placement与全臂私有场景 | native snapshot→真实两类消费者；占据集合/坐标一致，不以对象数量相同替代几何一致 |
| X-01…04 | 省略/显式关闭副作用一致；确认release后撤销且不写sensor hit；撤销RPC失败released仍真；新authority必须新native认证 | typed release/refresh链，物理执行端明确合成；旧map不能偷偷替代新的绑定 |

本表共36组，组内正/负变体均需独立记录。另做安装态原生集成：O真实服务→真实snapshot reader→planning host及请求边界；检查出/回 goal 同时带 unknown interior 和实测 pickup obstacle，目标/当前位姿/scene/模型身份可关联。只允许执行端使用明确合成 actuator，不能因此声称机械臂已走通。Native journal 控制不得仅用 ephemeral CLI。

默认关闭对照中：所有外部副作用必须一致；新的可选空 identity/信息性 trace 允许差异，并明确白名单。不要求改变了 CDR 的当前版本与 g11旧消息逐字节相等。

## T3: bounded single-box live procedure

环境固定为源 profile、主动场景/机器人/工具/标定/semantic依赖、O observer、rgbd_lidar、observed-only、冷启动全新世界，运行原箱序的第一箱一次。箱型/尺寸/物理初始姿态和生成器配置由工程从归档冻结到 input_manifest，不从评测真值反馈给在线决策。采样随机种子可配置则固定；不可配置则归档并说明随机性未控制。

1. 验证槽位空闲；有人运行则排队，不启动第二个世界。验证冻结集哈希、源码/安装一致、磁盘/内存余量。
2. 使用正式 rehearsal CLI：600s启动壁钟+90s清理。启动前失败不消耗产品单箱预算；仅在代码/输入零漂移、失败工件完整、零残留且仍在600s内允许继续。安装原生URDF reader的终态拒绝返回工程，不盲重启。
3. 准入需 STARTUP_READY、scored_units=0、实际加载库/有效控制参数匹配；采集录制跨度与各主题真实时间覆盖达标。启动排演仅证明启动。恢复配置接线已由T2验证，不给 rehearsal.py 塞不存在的参数。
4. 工程给出唯一 coverage1 合同：`qualification-campaign-v1`，`required_completed_boxes=1`，case `timeout_s=4200`，driver `3600s`，失败静止25s，最大额外容器jobs2、总额外运动4，恢复预算/所有采样字段取E0冻结文件。产品预算仅一次；禁止计分重跑、现场改阈值或扩预算。以上是实验资源限额，不是生产时延SLA。
5. 用现有 owner 发射。不得把“合规终止=机制通过=产品通过”合并：owner、采集、P1、产品四列分别给结论；full cycle失败原判保留。原生局部/connection若未行使，明确not_evaluated，不称基础设施全部解决。
6. 失败先持久化触发工件，由唯一owner发取消信号并清理；其他人不得重复stop。停止请求经control文件，owner单次SIGINT及最多180s清理。不能把20分钟前的startup成功覆盖本次终态失败。

### Minimum samples and verdicts

| 实际发生 | P1 live结论 | 产品结论 |
|---|---|---|
| 无合格need，或need未获调度 | not_evaluated | 独立按是否实际完成1箱判定 |
| 合格need→守卫/IK拒绝，预约/终止正确 | 该拒绝分支pass；观测增益与完整恢复not_evaluated | 通常INCOMPLETE，保持实际outcome |
| 实际观测但ROI gain=0，按预算返回/停止 | no-gain分支pass；观察收益未建立 | 实际FAIL/INCOMPLETE |
| 至少1次合格need、双程证据、ROI gain≥1、新检测/新map/新Prepare | 观察恢复路径已采样；其他未触发分支仍not_evaluated | 只有实际FULL_CYCLE_PASS且1箱才pass |
| 同场景输入认证自相矛盾、旧证书复用、unsafe继续/释放、越预算发新动作 | 违反对应不变量，fail | FAIL |
| 新真实障碍或来源变化导致合法fail-closed | 安全反应与变化谱系单列；不自动判同一几何回归 | 产品未通过；原因需输入对照证据 |

至少1个合格need和1次实际观测是评估观察收益的最小样本。未触发时禁止“为了凑样本”再发一箱或改初始地图；后续需要单独设计的新实验。单次ROI gain只证明获得信息，不证明容量收益。

## Evidence, budgets and replay

| Boundary | T1 / failure trigger | 必须保存的T2 | 窗口与检查 |
|---|---|---|---|
| 启动/采集 | 各阶段start/end、URDF/控制参数、cache与丢弃；资格失败触发 | build/config/加载库，录制就绪、各topic索引、真实stamp与clock | 实际内容前10/后5仿真秒；结构性缺窗不能改成pass |
| admission→need | 唯一candidate/branch、拒绝原因、needs数量；首次未合格/截断/身份失败 | measured box/抓取、hull、R_bc、release/settled、surface/volume/source、完整ROI、trace | 每个所用need的前后地图，而非事后latest；JSON/typed CDR，精确解码命令 |
| view→gain | 选视角、IK耗时、planning耗时、出/回执行、实际/预约计数、共同deadline | FK/当前关节/选中目标、模型/scene/ACM、MoveGroup goal/result、原始/settled/masked数据与receipts | 同一ROI unknown→free/occupied逐格差、两sensor进度字段；失败保留10/5秒窗 |
| reprepare→execute | 新/旧请求关联、每次map/native检查、carry/release/retreat阶段 | 新检测及domain、地图租约、local/connection/validation请求响应、轨迹、控制/attach/release确认 | 同一输入能重放；并发阶段用时间区间并集、不重复相加 |
| authority | apply/revoke/history/expiry与新旧身份 | 实际record、journal前后hash、RPC CDR、ReadCells、结构投影、negative控制输入 | 离线用精确case前/后状态，不伪造传感器时间窗 |

Live保留必需RGB/depth/CameraInfo/joints/TF及LiDAR来源链；不裁掉大主题让采集表面通过。沿用2GiB snapshot payload cap（producer/consumer共可能4GiB），记录实际序列化速率/留存跨度与进程内存，不能声称固定DDS24MB/s上限。每live磁盘64GiB、全g12上限128GiB、磁盘保留20GiB；离线新增probe证据上限2GiB。source journal运行状态单独声明可变，不把它当保护集静态文件；其路径配置和初始身份应冻结。原始证据和历史失败不覆盖、不自动删；到限先停，不降采集要求硬过门。

捕获开销：沿用既有常开采集，只新增有界的need/progress边界记录，不开全模块T3海量dump；新增记录上限64MiB/箱。额外开销无独立实测时标not_evaluated，不据此宣称性能提升。RAM峰值、RTF、CPU、I/O实际记录；工程冻结资源准入阈值，不能仅凭2GiB参数推断整栈内存可用。

完整性要求：所需文件均能按manifest SHA验证、request/map/branch身份可join、CDR有生成接口版本、索引含实际时间覆盖。缺件则capture=incomplete，结果仍保留，但不得拿来证明未被采集的因果。Truth/reference仅离线审计，不进入在线地图或选视角。

最终每箱记录：startup/init/observe/qualification、地图读取/组装、nominal生成/retention/frontier/continuation、抓取绑定、private scene构造、IK/local/connection/native recertification、trajectory time parameterization、carry/吸附/释放/retreat/回抓取区。native elapsed与分配budget分别列，未尝试不能算不可达；至少有1次对应stage才算该耗时被评估，无样本单列not_evaluated。不提前设置新的生产性能门槛。

## Commands and dispatch artifacts

正式派发前，工程必须生成不可变 `dispatch_bundle.json`（完整提交号、plan_revision、generation、hashes、expected_case_ids、全部实际argv、配置/输入SHA、资源值）、`protected.sha256`、唯一 `evaluator_contract.json`、`control.json` 和脚本。下面是现有真实入口与必须使用的参数结构；路径必须在派发bundle替换为绝对实值。未完成替换不是runnable合同，Claude不得自填/自冻结。

```bash
scripts/production/build.sh --evidence ABS_G12_BUILD
scripts/production/run.sh python3 scripts/production/check_install.py --output ABS_INSTALL_RESULT
# 安装态回归复用已保存runner与argv，输出全新证据；比较精确455 ID集合。
scripts/production/run.sh python3 ABS_INSTALLED_CONTROL_RUNNER ACTUAL_FROZEN_ARGS
# ROS-free native CTest：新目录配置+构建，不能借旧/tmp二进制自证。
cmake -S src/uld_occ_observer -B ABS_NATIVE_BUILD -DOBSERVER_WITH_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build ABS_NATIVE_BUILD --parallel 2
ctest --test-dir ABS_NATIVE_BUILD --output-on-failure --output-junit ABS_NATIVE_RESULTS
# 启动排演不带start，不带不存在的recovery参数。
scripts/production/run.sh python3 scripts/production/rehearsal.py --evidence ABS_REHEARSAL --semantic-deps ABS_SEMANTIC --build-receipt ABS_BUILD_MANIFEST --profile-config ABS_PROFILE --wall-time-s 600 --cleanup-time-s 90 --domain 7 --occupancy-backend observer --observation-sources rgbd_lidar
# 唯一计分owner：contract内部保存simulation.py完整argv，包括以下固定项。
# --start --box-count 1 --occupancy-backend observer --observation-sources rgbd_lidar
# --map-initialization observed-only --pickup-recovery-config ABS_RECOVERY
# --capture-physics --capture-suction-inputs --driver-timeout-s 3600 --failure-hold-s 25
scripts/production/run.sh python3 scripts/production/qualification_campaign.py --contract ABS_CONTRACT --control ABS_CONTROL --output ABS_OWNER --result-json ABS_OWNER_RESULT
scripts/production/run.sh python3 scripts/production/timing_report.py --run ABS_RUN --output ABS_TIMING
scripts/production/run.sh python3 scripts/production/failure_window.py --run ABS_RUN --output ABS_FAILURE_WINDOW
scripts/production/run.sh python3 scripts/production/lidar_evidence.py --run ABS_RUN --output ABS_LIDAR_RESULT
```

离线单命令最多15分钟，native构建/生产build各30分钟，T1/T2整体4小时；缺件/超时立即记录，不把额度扩充解释为授权。评测方只可在evidence下保存已冻结探针的副本/结果及指定control；新写或修改探针先退回工程登记冻结。不能改src/scripts/config、阈值、frozen hash或重写原判。原生服务使用隔离domain207；Gazebo仅domain7，前后确认无残留。未到真实来源的S4b、original3、混合箱序与容量探索均不在本次发射清单。

## Risks

当前三类未闭合输入：受测产品归属/提交、完整有来源recovery配置、边界取证与最终保护集。工程对其负端到端责任，不能让只读验收者替自己修源码或重冻身份。若T2已暴露机制bug，先修复和新代冻结，再评测，不能用单箱偶然成功覆盖。

P2/P3合成接线在T2完成；不额外开一个可混淆来源的合成全空先验Gazebo案例。真实来源未具备时P2/P3部署语义恒not_evaluated。P1单箱通过后，再另行制定original3→混合序→上限探索的产品实验，不在本代自动解锁。

## Pointers

- `docs/agents/discuss/2026-11-24_1028_g12-p1p3-eval-plan.md`
- `docs/status/evidence/p1_p3_observation_priors_eval/20261124/EVAL_PLAN.md`
- `docs/status/evidence/p1_p3_observation_priors_eval/20261124/mailbox_audit/result.json`
- `docs/architecture/observation_priors.md`
- `docs/architecture/validation.md`
- `scripts/production/SIMULATION.md`
- `.cursor/rules/debug-evidence.mdc`
- `docs/status/evidence/p1_p3_implementation/20261122/collected_cases.json`
