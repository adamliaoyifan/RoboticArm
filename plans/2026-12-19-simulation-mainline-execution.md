# 将双引擎仿真功能链路合回 master

目标是让开发者在干净工作树中，用 MuJoCo 完成单箱和双箱装载，能逐箱追溯 LiDAR 建图、支撑面、策略落点、六段认证、抓取、搬运、释放和落稳。Isaac Lab 只验安装、启动、单箱落地与清场。

2026-12-19 已确认范围。前置归档（PR0）与四个工程 PR 均待执行。原始依据见[仿真现状与策略评估](2026-12-19-simulation-status-and-strategy.md)。本文记录后续决策，替代旧计划中首批合入需要三后端、双步长和正式性能签收的安排。

## 交付顺序与依赖

先完成前置归档（PR0），再按 PR1、PR2、PR3、PR4 串行推进。PR0 在原主工作树将 3028 项历史未提交清理变更归档至独立备份分支并恢复干净 `master`。只有 PR1 从干净的 `master` 提交起步。其余 PR 依次基于上一个通过验证的提交，可以堆叠评审。PR4 汇总后才将已评审的变更按顺序合回 `master`。下列编号是计划编号。

| PR | 依赖 | 允许修改的主要范围 | 可见结果 |
|---|---|---|---|
| PR0 主树归档 | 原主工作树 `master` | 仅做备份分支归档与主工作树清理，不改产品代码 | 主工作树 `master` 保持 `git status` 为空，PR4 合入无阻塞 |
| PR1 仿真最小安装 | PR0 后的干净 `master` 与参考 `f9d82f6d` | `src/luggage_sim_runtime`、`src/luggage_newton`、`src/luggage_gazebo`、必需的共享包与安装依赖、`scripts/production` | 两后端使用本次安装，能分别启动、落地、通过落地脚本校验并退出；慢速超时收束到显式开发开关 |
| PR2 入口与回位碰撞 | PR1 | `src/luggage_planning` 的 `single_path_certification.py`、`view_motion.py`、`return_observation.py`、`src/luggage_sim_runtime` 的入口与回位、`container_collision.stl` 共享规划网格或认证层复核及测试 | 统一消除 8k 规划网格与 130k 原网格的非保守偏差，补扫和回位在保持已放箱、ULD 壁与实时 OCC 避障前提下提前拒绝危险路径 |
| PR3 逐箱闭环与落稳 | PR2 | 真值取箱、LiDAR、OCC、决策与执行的必要接线，`scripts/production` 的落稳序列检查、逐束模式强校验、验收、复算与测试 | 同版 MuJoCo 单箱、双箱逐箱通过（含释放后落稳序列、首箱漂移与持箱最小间隙记录），Isaac Lab 基础回归通过 |
| PR4 合入复核 | PR3 | `docs/runbooks`、`scripts/production/SIMULATION.md`、计划和小型证据索引 | 可重建、可复核的候选版本，按序合回干净 `master` |

PR0 的归档清单、PR1 的入口与开发开关行为、PR2 的观察与回位动作、PR3 的真值边界及落稳验收结果交由项目负责人评审。PR4 提供最终差异和证据，确认后合入。若 PR4 需要改运行代码，回到对应 PR 修复并重跑受影响项。

## 首批边界

- 主验证配置为 MuJoCo、10 ms、逐束双精度 LiDAR。双箱允许都放在地板。保持原生规划认证、碰撞保护、未知区阻挡、支撑率和落稳判据。按[碰撞契约](../docs/architecture/collision_policy.md)区分数值接触、穿入和证据缺失。逐束模式与双精度几何写入 `manifest.json` 并由 `accept_simulation.py` 强制校验，禁止仅靠环境变量且漏设时静默通过。
- 仅显式仿真模式 `--sim-pickup-truth` 可读取当前来箱的几何尺寸、朝向、位置和吸附面。保留视角 IK 所需标定，暂停 YOLO。已放箱的实测高度、支撑面、方向和阻挡必须来自生产观测链。仿真状态可用于执行和事后核对，禁止回填策略输入或预设落点。
- 沿用[坐标契约](../docs/architecture/frame_contracts.md)。抓取、释放 TCP 记录在 `world`，箱心和支撑高度记录在 `container_link`。区分箱心、箱底、实测顶高和标定地板。使用同一仿真时钟。
- Isaac Lab 留作训练平台。取消 Kamino 强制验收，保留共享机械臂、碰撞、时钟和资产代码。现有 `--newton-*` 参数仍为共用接口。Gazebo 仅做迁移回归，保留现有默认行为。
- 记录时间和资源，不以实时率、绝对秒数、优化倍数、P 或 D 预算否决本批。保留卡死保护、动作截止、仿真时间静稳窗口和清场超时。`newton_clock.py` 的 2 倍驱动超时与 `settle_timeout=120 s` 收束到显式开发开关（例如仅在 `--sim-pickup-truth` 或显式参数启用时生效），不改变默认步进运行的超时与静稳上限。禁止通过跳步、跳箱或放宽物理阈值换取通过。

## PR0　归档整理主工作树 `master`

- [ ] **盘点**。核对原主工作树 `/home/adamliao/work/elfin_humble_ws` 的未提交修改、删除与未跟踪文件，区分历史文档清理变更、待保留的新计划文档与无关个人文件（如根目录临时 PDF）。
- [ ] **归档**。将未提交的历史清理与文档变更保存至独立本地归档分支（如 `archive/master-doc-cleanup-20261219`），不丢失任何改动；把本次计划与评估文档按需纳入或暂存至工作树外。
- [ ] **复核**。恢复主工作树 `master` 至干净状态，确认 `git rev-parse master` 仍为预期基线且 `git status --porcelain` 为空，再切出 PR1 工作树。

## PR1　提取能独立安装的最小变更

- [ ] **输入**。确认 PR0 已完成且目标 `master` 干净。记录目标 `master` SHA（此机快照 `56b1c3ec`）和参考 `feat/sim-chain-dev@f9d82f6d`。新建独立工作树开发 PR1。
- [ ] **文件**。采取机械裁剪口径，不手工逐条挑选 237 个历史提交。整包承接 `master...f9d82f6d` 中必需的 `src/` 与 `scripts/production/` 差异；将 `research/newton_scene` 裁剪为 `inputs.py` 中 `SCENE` 所列 16 个文件、`resource_probe.py` 引用的 `resource_cases.py` 及它们的直接传递依赖与单测；同步检查 `research/packing_newton` 引用清单，排除独立实验、性能战役、历史产物和权重。
- [ ] **改动**。按共用运行时、后端适配、安装入口分提交。逐项说明对 `luggage_msgs`、`luggage_description`、`luggage_perception`、`uld_occ_observer`、`luggage_decision_core` 和 `luggage_planning` 的必要变更。将 `newton_clock.py` 的 2 倍驱动超时与 `newton_operation_launch.py` 的 `settle_timeout=120 s` 收束到显式开发开关。补齐 `M1` 与 `I1` 的只读落地检验脚本（校验 `steps.jsonl` 高度下降、地板接触、末段稳定、无穿地）。保留参考版的真值取箱、逐束 LiDAR、活动箱接触隔离、双箱交接和复算入口，供 PR2 实跑。不得整支引入 A、B 研究分支。
- [ ] **单测**。执行附录 B 的安装与入口测试，并用 `python3 -I` 隔离导入检查证明裁剪后的安装包与脚本无缺模块。验证默认运行保持原超时与静稳上限，显式开发开关才放宽。删除临时副本里的绑定文件、替换资产摘要或混入旧构建回执均须被拒绝。
- [ ] **实跑**。执行附录 A、C 的 M0、I0、M1、I1，并对 M1、I1 运行只读落地检验脚本。分别检查后端身份、回执、仿真步、实际落地稳定和退出。新工作树无旧安装仍可完成全流程。
- [ ] **资源**。按附录 E 先记录参考树同场景，再记录本版构建、启动、落地、清场的耗时和资源。无法启动或证据缺失须单列原因。

本机起点可用以下命令复核。新建分支命令只在首次执行 PR1 时运行。

```bash
source scripts/setup/env.sh
git rev-parse master feat/sim-chain-dev
git rev-list --left-right --count master...f9d82f6d
git diff --stat master...f9d82f6d
git diff --name-status master...f9d82f6d -- src scripts/production research
git worktree add -b integration/sim-mainline-pr1 ../elfin-sim-mainline-pr1 master
```

## PR2　修复补扫和回位的碰撞漏判

实测 `f9d82f6d` 源码证实，放后回位（`return_observation.py`）与主 6 段、放后补扫已纳入 ULD 壁、已放箱体与实时 LiDAR-OCC 占据和未知体素。`mj1` 与 `isaac1` 发生碰撞的直接原因是规划使用的 8,000 面 `container_collision.stl` 相对执行端 130,260 面原始 ULD 网格在碰撞前连续 12 步系统性高估 1.30 mm 到 1.82 mm 间隙，且 `observe_pose` 直接调用 `MoveGroup`（`plan_only=False`）未经过原生 10 ms 密集复核。

- [ ] **输入**。先用 PR1 的安装版本复现下表两条历史窗口。原件在 `/tmp/elfin-sim-chain-dev/docs/status/evidence/sim-chain-dev/`。取各自 `process.json`、`world/collision.json`、`world/steps.jsonl` 和相邻目标关节记录。缺原件时标记缺证并重采，不猜轨迹。
- [ ] **文件**。从 `joint_operation/single_path_certification.py`、`view_certification.py`、`view_motion.py`、`return_observation.py`、`luggage_sim_runtime/operation_entry_survey.py`、`operation_motion.py`、`luggage_description/scene_mesh_utils.py`（`container_collision.stl` 装载入口）与 `research/newton_scene/motion_clearance.py` 追踪调用。仅修改证实失效的边界及其测试。
- [ ] **复现**。固化两个最小离线回归夹具。按相同坐标变换、实际关节和目标关节，比较规划网格与原始网格。记录首个分歧段、两侧最近点、网格摘要、接触策略及实际拒绝原因。分别验证简化误差、关节跟踪误差和采样间隔。
- [ ] **改动**。优先在共享规划 ULD 网格或认证层统一解决 8k 与 130k 的非保守偏差（使用经证明保守的外包规划网格，或在执行前复用原面/原生认证复核），让补扫、回位与主 6 段共同受益。将 `observe_pose` 的补扫与回位改为执行前经保守或原面复核，保留已放箱、ULD 壁和实时 OCC 避障链路，危险候选在执行前拒绝并重选。保留原执行碰撞保护。禁止屏蔽工具碰撞对、关闭补扫或只换默认视角。
- [ ] **单测**。两条历史危险路径均被拒绝。相邻可行姿态和真实安全路径仍通过。覆盖路径中间相交、已放箱或 OCC 阻挡回位、缺失几何及变换错误。检查两种网格下的判定和拒绝阶段。
- [ ] **实跑**。执行附录 C 的 M2 和 M4。M2 必须在回执中确认补扫实际发生。M4 必须确认首箱释放后的回位（含已放箱、ULD 壁与实时 OCC 避障）、次箱取箱均发生。对两个历史窗口独立复放，包含 Isaac Lab 来源的共用回位路径。缺失动作、提前停止或仅安全拒绝均不能签收闭环。
- [ ] **资源**。与 PR1 对照规划尝试数、碰撞检查耗时、最小间隙和同一动作墙钟。旧路径中途失败时只对比共同前缀，完整耗时另列。

| 历史样本 | 首次拒绝 | 执行检查 | 同姿态规划网格间隙 |
|---|---|---|---:|
| `mj1`，补扫配置 `entry_survey_surface.json` | 步 4491，44.91 s | ULD 与 `suction_panel` 相交 | 1.298 mm |
| `isaac1`，默认观察，首箱后回位 | 步 21073，210.73 s | ULD 与 `mid360_mount_frame` 相交 | 1.649 mm |

原始与规划 ULD 网格分别为 130,260 和 8,000 个三角面。间隙差已有实测，首次错误决策仍待定位。两个数值不能直接用作统一膨胀量。历史运行未使用真值取箱，须保留原关节窗口以隔离新取箱路径带来的差异。

## PR3　逐箱证明安装态感知、落稳与装载闭环

- [ ] **输入**。使用 PR2 的安全观察路径，冻结同一候选提交、资产、配置和安装回执。执行前逐项核对附录 A。任何运行代码变更都需重新构建。
- [ ] **文件**。核对 `truth_pickup.py`、`vacuum.py`、`environment.py`、`mujoco_world.py`、`isaaclab_world.py`、`sensors.py`、`luggage_sim_runtime`、`chain_planes.py`、`chain_timing.py`、`accept_simulation.py`、`simulation_verdict.py`。优先补齐现有验收器的释放后落稳序列校验、逐束双精度强校验、缺证拒绝与逐箱证据关联。
- [ ] **改动**。按运行 ID、活动箱实体和代次、仿真时间、地图版本、Prepare 请求与证书摘要串联下表。在 `manifest.json` 写入并在 `accept_simulation.py` 强制校验实际生效的逐束模式与双精度几何（漏设或降级时拒绝）。在 `accept_simulation.py` 与 `chain_timing.py` 补齐**释放后状态序列落稳校验**（不再仅取 `steps.jsonl` 最后一帧），明确并检查量化判据：释放后至少连续观测 2 s 仿真时间窗口，末段线速度与角速度收敛至静稳上限内、横滚与俯仰倾角不超过 1°、存在实际地板支撑接触且无穿地、以及双箱运行中首箱在次箱执行期间水平与竖向漂移不超限。在 `chain.json` 额外输出每箱**持箱阶段最小原面间隙**以暴露默认 10 mm 包络的安全余量。对缺失回执给出首错，保留失败前已完成箱的证据。
- [ ] **单测**。构造陈旧来箱、错误代次、错位姿、错地图、证书与轨迹不符、缺释放回执、首箱接触混入次箱、释放后未落稳或首箱漂移超限、逐束模式降级为 midpoint 或单精度等负例。逐项拒绝。真值入口在非仿真、未启动或非指定模式下不得启用。
- [ ] **实跑**。全新安装后串行完成附录 C 的 M0 至 M4、I0 和 I1。按附录 D 独立复算。M2、M3 和 M4 原进程成功，原验收模式为 `environment_pickup_truth`，原判定与复核均为 `PASS`。M4 必须完成两次不同代次的完整动作。
- [ ] **资源**。按附录 E 报告每箱准备、取箱真值时刻至释放、完整箱周期和完整进程。确认计时对应实际完成的动作和箱数。

| 逐箱检查 | 通过依据 |
|---|---|
| LiDAR 与 OCC | 检查有效帧、点时、TF、去畸变与生产积分，强制确认 `ray_timing=per_ray` 与 `geometry_precision=double`。保存地图版本、已知与未知范围。次箱 Prepare 使用首箱释放并重新观测后的地图 |
| 支撑与分割 | 核对等高连通区域、实测顶高、有效支撑片和未知阻挡。双箱关联首箱投影与第二次策略输入。记录判向缺失，禁止伪造可承载方向 |
| 策略与规划 | 保存请求、候选尝试及拒绝原因、箱心、偏航、支撑率、释放间隙。按绑定配置验支撑率与放置后覆盖率，当前均为 0.60。核对接近、吸取、抬升、搬运过门、释放、回撤六段及原生认证 |
| 抓取与持箱 | 活动箱身份与真值时间一致。吸附前的接触属于当前箱。持续推进已放箱，禁止其支撑接触污染持箱计数。记录持箱全过程最小原面间隙 |
| 释放与落稳 | 对齐吸附、解除、进入自由运动的位姿和速度。用释放后连续状态序列验证落稳（速度收敛、倾角不超 1°、存在实际地板支撑且无穿地），记录最终箱心相对目标的偏差。缺落稳证据不得用最后一帧或机械臂静稳替代 |
| 双箱与关停 | 检查两箱最终状态、首箱在次箱执行期间的位姿漂移、实际完成箱数、无碰撞、无遗留进程。不得用跳箱、单箱重启两次或仅完成规划代替 |

`environment_pickup_truth` 中独立物理冲量阶段当前为 `NOT_APPLICABLE`。以上功能与落稳状态序列验收不签发逐箱接触冲量、F3 物理资格、F4 容量、实机一致性或二层叠放结论。

## PR4　复核最终差异并提交合入评审

- [ ] **输入**。冻结待合入版本，记下各 PR 的来源提交、取舍、测试、失败记录和对照。检查 `master` 是否前移。重新集成后以最终候选重建，禁止沿用不同 SHA 的构建回执。
- [ ] **文件**。更新 `docs/runbooks/sim-chain-development.md`、`sim-chain-decisions.tsv`、`sim-chain-runs.json` 和 `scripts/production/SIMULATION.md`。列出依赖、复跑命令、逐项判定和已知限制。提交小型摘要，原始运行和安装目录留在证据区。
- [ ] **单测**。执行附录 B，核对 `git diff --check master...HEAD`、包与安装文件清单，确认生产默认、真值开关边界及物理门槛未被意外修改。
- [ ] **实跑**。逐项检查附录 C、D 的最终候选回执。同一 SHA 和相同输入可复用 PR3 原始封存。补做 Gazebo 迁移启动回归。仅文档变更也要注明实测 SHA 与最终 SHA 的差异。
- [ ] **资源**。核对运行 ID、箱数、采样完整性及时间范围，单列漏采、失败和不可比项。
- [ ] **合入**。为每个检查列出 `PASS`、`FAIL` 或 `BLOCKED` 及证据路径。必需功能缺证或失败时停止合入，修复后换新目录复测。评审通过后按序合入。回归时按依赖逆序撤回相关变更，保留原始证据和其他人的工作。

## 附录 A　准备干净安装

以下命令供后续执行者使用。每次候选验证在该提交的新工作树中从根目录执行。先退出 conda，确认无其他工作区覆盖层。不要复用旧 `build`、`install`、`log`。本机路径按参考树运行手册给出。

```bash
source scripts/setup/env.sh
set -eo pipefail
test -z "${CONDA_PREFIX:-}"
test -z "$(git status --porcelain)"
test ! -e build && test ! -e install && test ! -e log || exit 1
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ELFIN_LIDAR_RAY_TIMING=per_ray ELFIN_LIDAR_GEOMETRY=double
export LUGGAGE_SEMANTIC_PYDEPS="$HOME/work/elfin_humble_ws/third_party/python/pydeps-frozen"
export ISAACLAB_PATH="${ISAACLAB_PATH:-$HOME/IsaacLab}"
S="$PWD/scripts/production"
ASSETS="$HOME/.local/share/elfin-assets/newton/a5-492adf93-v1"
PY="$HOME/.local/share/elfin-envs/packing-pe-merged/bin/python3.12"
LOCK=/tmp/elfin-contact-lidar-policy-gpu.lock
test -x "$PY"
test -f "$ASSETS/manifest.json"
test -f "$LUGGAGE_SEMANTIC_PYDEPS/DEPLOYED.json"
test -x "$ISAACLAB_PATH/_isaac_sim/python.sh"
VENDOR=third_party/perception/vendor
for item in clip_models clip_pkg deps yolov8s-world.pt; do
	if [[ ! -e "$VENDOR/$item" ]]; then
		cp -a "$HOME/work/elfin_humble_ws/$VENDOR/$item" "$VENDOR/"
	fi
done
test -z "$(git status --porcelain)"
mkdir -p docs/status/evidence/sim-mainline
D=$(mktemp -d "$PWD/docs/status/evidence/sim-mainline/run.XXXXXXXX")
git rev-parse HEAD > "$D/revision.txt"
"$S/build.sh" --newton-python "$PY" --newton-assets "$ASSETS" --evidence "$D/build"
source scripts/setup/env.sh
"$S/run.sh" /usr/bin/python3 "$S/check_install.py" --output "$D/install-check.json"
```

核对 `build/manifest.json` 的 `passed`、`revision`、`dirty`、`concurrent_changes`、资产摘要及实际安装来源。上例仅在新工作树补齐 Git 忽略的本机离线资产。保留安装检查所需的语义资产，真值模式无需运行 YOLO。

## 附录 B　单测与历史复核

在附录 A 的同一 Bash 环境中运行。对有历史数据依赖的测试设置真实 `NEWTON_HISTORY`。记录跳过项及原因，必需场景不能用跳过代替通过。

```bash
"$S/run.sh" /usr/bin/python3 -m pytest -q -o "pythonpath=$PWD/src/luggage_perception/test $S" \
	src/luggage_newton/test/test_bundle_install.py \
	src/luggage_newton/test/test_truth_pickup.py \
	src/luggage_gazebo/test/test_entry_surface_views.py \
	src/luggage_gazebo/test/test_entry_view_intent.py \
	"$S/test_simulation.py" "$S/test_accept_simulation.py" \
	"$S/test_chain_planes.py" "$S/test_chain_timing.py"
```

按 PR 实际包含的文件分批运行。PR2 加入两条新建的历史窗口测试，PR3 加入逐箱错配负例。PR4 执行全集。带 `ELFIN_TEST_ASSETS` 和 `ELFIN_TEST_NEWTON_PYTHON` 的 `test_environment.py` 会启动真实后端，须另排独占时段，不能代替安装态验收。

## 附录 C　串行运行安装态矩阵

遵守[仿真生命周期](../.cursor/rules/sim-lifecycle.mdc)和[证据规则](../.cursor/rules/debug-evidence.mdc)。每次只启动一个世界，禁用 GUI 和 RViz。先检查 `/tmp/elfin_humble_sim.pid`、启动进程、桥接残留、GPU 上下文及 `/clock` 发布者。发现其他人的任务时排队。启动前要求零个旧时钟，运行中只允许一个发布者。驱动器退出后立即按规则对本次拥有的启动树执行 `scripts/stop_sim.sh`，失败也要清场。复查后才可运行下一行。禁止按名称批量杀进程。

| ID | 场景 | 必查结果 |
|---|---|---|
| M0、I0 | MuJoCo、Isaac Lab 各一次无动作启动 | `ready`，驱动就绪，无抓取动作，清场 |
| M1、I1 | 各一次 100 步单箱落地 | `diagnostic`，`CLOCK_ONLY_COMPLETE`，并由 PR1 新增的只读落地脚本校验 `steps.jsonl` 满足高度下降、地板接触、末段稳定、无穿地。若 100 步（1.0 s）观察窗不足，保留首跑并延长步数 |
| M2 | MuJoCo 双箱，启用原入口补扫 | 确认实际视角、补扫、回位和原面碰撞检查，安全完成两箱 |
| M3 | MuJoCo 默认观察单箱 | 逐箱检查表通过，完成 1 箱 |
| M4 | MuJoCo 默认观察双箱 | 同一世界完成 2 箱，首箱进入次箱地图和策略输入 |
| G0 | Gazebo 迁移启动 | 原入口启动、就绪、清场。单列迁移结果，不要求训练或多箱物理验收 |

每次只选一个 ID，保留失败目录。复跑另设新目录名。以下脚本以 `M3` 为例。无动作与落地测试同样核查 `hello.json`、`steps.jsonl`、`manifest.json` 和 `acceptance.json`。落地步没有装载代次，资源采样目录与步记录分开，避免按装载周期解析。

```bash
ID=M3
ENGINE=mujoco
COUNT=1
EXTRA=()
case "$ID" in
	M0|I0) STEPS=40000; EXTRA=(--newton-arm --newton-cycle --newton-sensors both) ;;
	M1|I1) STEPS=100 ;;
	M2|M3|M4)
		if [[ "$ID" != M3 ]]; then COUNT=2; fi
		STEPS=$((60000 * COUNT))
		EXTRA=(--newton-arm --newton-cycle --newton-sensors both --start --sim-pickup-truth --box-count "$COUNT")
		if [[ "$ID" == M2 ]]; then EXTRA+=(--entry-survey-config "$S/config/entry_survey_surface.json"); fi
		;;
	*) exit 2 ;;
esac
if [[ "$ID" == I* ]]; then ENGINE=isaaclab; fi
RUN="$D/$ID"
PROBE="$RUN"
WORLD="$RUN/world"
if [[ "$ID" == M1 || "$ID" == I1 ]]; then PROBE="$RUN-resources"; fi
flock "$LOCK" /usr/bin/python3 "$S/resource_probe.py" "$PROBE" \
	"$S/run.sh" /usr/bin/python3 "$S/simulation.py" \
	--sim-engine "$ENGINE" --domain 88 --newton-assets "$ASSETS" \
	--newton-dt-ms 10 --newton-clock-steps "$STEPS" "${EXTRA[@]}" \
	--evidence "$WORLD" --build-receipt "$D/build/manifest.json"
```

G0 在独立时段使用 Gazebo 原入口。检查启动报告和清场状态。若需要重复预演，按 `scripts/production/SIMULATION.md` 使用 `rehearsal.py`，不覆盖原结果。

```bash
ROS_DOMAIN_ID=7 flock "$LOCK" /usr/bin/python3 "$S/resource_probe.py" "$D/G0-resources" \
	"$S/run.sh" /usr/bin/python3 "$S/simulation.py" \
	--sim-engine gazebo --domain 7 --evidence "$D/G0/world" \
	--semantic-deps "$LUGGAGE_SEMANTIC_PYDEPS" --build-receipt "$D/build/manifest.json"
```

## 附录 D　独立复核与逐箱报告

每次清场后执行。G0 先设 `WORLD="$D/G0/world"`。原验收失败即保留失败，复核通过不能覆盖原判定。

```bash
"$S/run.sh" /usr/bin/python3 "$S/accept_simulation.py" "$WORLD" --output "$WORLD/../recheck.json"
cmp "$WORLD/acceptance.json" "$WORLD/../recheck.json"
```

仅 M2、M3、M4 生成逐箱报告。核对 `boxes` 条数、`arrival`、`decision.map_revision`、`decision.planes`、`decision.target_container_m`、`decision.legs`、`decision.certificate`、`release_seq`、释放后落稳序列摘要、持箱最小原面间隙和 `final_pose_container_xyz_xyzw`。计时脚本不代替独立运动认证。

```bash
"$S/run.sh" /usr/bin/python3 "$S/chain_timing.py" "$RUN" > "$RUN/chain.json"
```

## 附录 E　如何记录性能与失败

- 每个候选先记录上一版同资产、同参数、同工作量的基线。旧 `master` 无相应入口时写明不可比，使用 `f9d82f6d` 的已验证路径做参考。历史 `truthmj6` 为单箱，`truthmj7` 为双箱。两者均为地板放置，尚未验证本次候选。
- 用 `resource_probe.py` 记录完整进程墙钟、进程树 CPU、峰值 RSS、进程显存、整卡 GPU 利用率和漏采。按资产摘要、引擎、步长、箱数及场景分行。区分进程与整卡，区分纯物理、准备、抓放和完整进程。缺采样或 `capture_ok=false` 单列证据问题，禁止将漏采写成零消耗。
- 每次保存命令、SHA、构建回执、资产和配置摘要、运行 ID、判定模式、退出码、首错、清场结果及封存摘要。执行时在 `$D` 下建逐项索引。保留失败和重跑的不同 ID。只在临时副本上做篡改负例。
- 首次失败时冻结相关请求、前后状态、地图与传感器时间、关节轨迹和碰撞证据。按最早异常阶段回查。缺承载证据归入观测或接触问题，未尝试落点归入策略准入，轨迹拒绝归入认证，释放后漂移归入执行或物理。保留未定原因。

## 合入后的独立任务

| 顺序 | 后续任务 | 首个可验证结果 |
|---|---|---|
| 1 | 二层叠放 | 复算 `truthmj5` 与 `truthmj7` 的连续顶高和判向差异。构造地板受限场景，让策略自主选上层。核实实际由下箱承载并完成六段认证与释放落稳 |
| 2 | MuJoCo 原 STL 接触 | 从 `feat/contact-capacity` 提取原面候选。安装态核对有效碰撞来源、逐箱冲量、静载、穿透与分离承载。此后再做正式容量评测 |
| 3 | 实机录包对齐 | 补独立配准、重复采集、参考几何、有效面片和同源 Prepare。逐层验点云、支撑平面、策略与轨迹。轨迹可不同，须在参考场景复认证 |
| 4 | Isaac Lab 训练 | 传统链路稳定后冻结观测与动作接口。先跑无 ROS 的批量决策样例，复用几何、支撑和未知区规则，再送 MuJoCo 闭环验证 |
