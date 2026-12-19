# 双引擎仿真功能链路交付与复跑

首批验证 MuJoCo 单箱、双箱和入口补扫。Isaac Lab 只验证干净安装、无动作启动、单箱自由落地和清场。Gazebo 保留默认入口，只做迁移启动回归。Kamino 保留共用代码，退出本批必验矩阵。

[决策和反例](sim-chain-decisions.tsv)记录每次改动依据。[本机运行索引](sim-chain-runs.json)按 `roots[root]/id` 定位原始目录。索引含原始 SHA、构建和资产摘要、封存摘要、启动命令所在文件及逐箱指标。路径在本机独立工作树下，删除工作树前先保全原件。仓库只提交小型摘要。

## 交付边界

| 评审单元 | 范围 | 应先检查 |
|---|---|---|
| PR1，`2777ecb0..4af69587` | 共用运行时、安装、后端及落地核验 | 安装清单、求解器改动、默认超时与真值开关 |
| PR2，`4af69587..1633bd2f` | 补扫、回位及六段下发前原网格复核 | 两个历史窗口与 M2 实时拒绝重选，保留 MoveIt、OCC 和执行保护 |
| PR3，`1633bd2f..72a97e94` | 来箱稳定、感知绑定、逐箱交接与落稳 | M2、M3、M4 完整原判、独立复核及逐箱报告 |
| PR4，`72a97e94..integration/sim-mainline-pr4-final` | 复跑手册、实测索引与评审材料 | 运行源码不变。评审时用 `git diff --name-status` 复查 |

实际基线为本地 `master@2777ecb0`，包含原计划快照 `56b1c3ec` 之后的清理提交。参考树为 `feat/sim-chain-dev@f9d82f6d`。PR1 按必要目录整体提取，未逐条合入 237 个历史提交。保留 `luggage_newton.inputs.SCENE` 列出的 16 个场景模块、资源工具的 `resource_cases.py`、直接引用的设备和传感器代码与测试。排除两条研究分支的实验、历史数据、模型权重和独立硬件启动改动。构建仍需要本机离线资产。

| 共用包 | 为什么需要 |
|---|---|
| `luggage_msgs` | 以 V2 清除、终结和生成服务区分当前箱与新一代来箱 |
| `luggage_description` | 统一运行配置、支撑与覆盖要求、载荷包络及来源记录 |
| `luggage_perception` | 复用吸附面、标定和取箱参数，保留测量模式 |
| `luggage_mapping`、`uld_occ_observer` | 传递观测配置和实测顶高，保留 OCC 未知区与地图版本 |
| `luggage_decision_core`、`luggage_packing` | 按地图、方向、支撑率与标定地板生成候选，绑定场景及六段规划 |
| `luggage_planning` | 共享 MoveIt 节点、放置准入、复算参数及放后覆盖要求 |
| `luggage_sim_runtime`、`luggage_gazebo`、`luggage_newton` | 复用动作驱动、时钟、碰撞、传感器和来箱生命周期，隔离后端进程 |

### 实际验证了什么

1. 只在显式启动的步进仿真使用 `--sim-pickup-truth`。同一来箱代次连续支撑且速度合格 100 ms 后，从当步网格与姿态获取尺寸、位置、朝向和可吸附面。保留标定，跳过 YOLO。地图与落点仍由生产链生成。
2. 读取 `lidar_frames.jsonl` 的点时、运动覆盖、命中和模式，并对照 `manifest.json`。回位时可能出现全无回波的完整帧，此时命中点时间极值为空。检查各帧时间连续、命中与无回波数之和等于总射线数，单列空帧并拒绝整场无回波。用 Prepare 记录的 ReadSurface 响应复算已知、未知与四连通等高区域，在 `container_link` 下对照已放箱投影，按真实支撑片并集核对覆盖。未知体素保留阻挡。等高连通分区用于核查策略输入，不能证明实机平面分割精度。
3. 绑定 Prepare 请求、地图版本、方向和候选尝试。按原生 ValidateRouteV2 请求与响应、实际下发轨迹和六个终态依次验证接近、吸取、抬起、过门、释放、回撤。支撑率和放后覆盖率本次均要求至少 0.60。箱心和支撑高度用 `container_link`，抓放 TCP 用 `world`。
4. 观察路径先规划，再对实际下发轨迹按不超过 10 ms 的间隔及结点复核手臂、工具与 130,260 面 ULD 的距离。主六段也做原面检查。碰撞候选在下发前拒绝，观察路径可重选。该检查补充现有场景与执行保护，采样通过不能证明任意两帧间连续无碰撞。
5. 检查实际吸附与释放的代次、时钟、位姿和速度交接。活动箱接触独立计数。按箱记录地板支持，持箱阶段检查与环境、已放箱的最小原面间隙。次箱必须在同一世界运行，使用首箱释放后已更新的地图和已放箱身份。
6. 每箱从释放后的第一帧起按原网格顶点检查地板穿入，沿用 [1 mm 碰撞容差](../architecture/collision_policy.md)。最后连续 2 s 需有地板接触，足迹位于有限地板内，线速度不超过 0.02 m/s、角速度不超过 0.05 rad/s，横滚与俯仰各不超过 1°。10 ms 档含首尾共 201 个样本。首箱在次箱到达前也必须通过该窗口。次箱期间首箱相对交接时的水平及竖向漂移分别不超过 10 mm。末态箱心到目标的三维距离不超过 20 mm。速度、漂移和位置误差界为本批功能校验采用的工程判据。仅落地诊断使用 0.5 s 末窗，另验下落与起点无接触。

MuJoCo 的一个 10 ms 世界步含 20 个 0.5 ms 内部步，接触时间常数为 1 ms。Isaac Lab 的行李采用凸分解。这两处会影响相应引擎的非真值运行。材料、宏步、传感器与控制时钟保持一致。落地检查使用每个宏步的状态与原生接触计数，不能替代子步冲量审计。

## 重建

在没有旧 ROS 覆盖层、已退出 conda 的 Bash 终端运行。复核已有目录时使用其原工作树与构建，以下命令用于全新复跑。若重新集成产生新 SHA，必须重建，不能挪用历史回执。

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
/usr/bin/python3 "$S/resource_probe.py" "$D/build-resources" "$S/build.sh" --newton-python "$PY" --newton-assets "$ASSETS" --evidence "$D/build"
source scripts/setup/env.sh
"$S/run.sh" /usr/bin/python3 "$S/check_install.py" --output "$D/install-check.json"
jq -e --arg revision "$(git rev-parse HEAD)" \
  '.passed and .revision==$revision and (.dirty|length)==0 and (.concurrent_changes|length)==0' "$D/build/manifest.json"
jq -e '.passed' "$D/install-check.json"
```

依赖 ROS 2 Humble、系统 Python 的 MuJoCo、带 Newton 与 Warp 的独立工作进程、Isaac Lab 及对应 Isaac Sim。版本与配置入口见 [SIMULATION.md](../../scripts/production/SIMULATION.md)。用 `-I` 验证安装时，系统解释器只加入本次 install、ROS 和入口脚本路径，独立解释器只加入安装内 `_bundle` 的 devices、src/luggage_newton 和 research/newton_scene。避免使用源码树冒充安装版本。

在以上会话中分别检查两个解释器的实际导入路径。

```bash
"$S/run.sh" bash -c '/usr/bin/python3 -I -B - "$1" "$PYTHONPATH"' isolate "$PWD" <<'PY'
from pathlib import Path
import sys
root=Path(sys.argv[1])
installed=root/'install'
sys.path[:0]=[s for s in sys.argv[2].split(':') if s and (Path(s).is_relative_to(installed) or s.startswith('/opt/ros/humble/'))]+[str(root/'scripts/production')]
import luggage_newton
from luggage_newton import uld_guard, truth_pickup, inputs, control
from research.newton_scene import motion_clearance
from luggage_sim_runtime import operation_motion
from luggage_planning.motion import offline_ik
import accept_simulation, check_drop, chain_timing, chain_execution
for mod in [luggage_newton,uld_guard, truth_pickup, inputs, control, motion_clearance, operation_motion, offline_ik]:
 print(mod.__file__, flush=True)
 assert Path(mod.__file__).resolve().is_relative_to(installed)
print('isolated OK')
PY
bundle=$(find install/luggage_newton -type d -name _bundle -print -quit)
"$PY" -I -B - "$(realpath "$bundle")" <<'PY'
import sys
from pathlib import Path
root=Path(sys.argv[1])
sys.path[:0]=[str(root/p) for p in ('research/packing_newton/devices','src/luggage_newton','research/newton_scene')]
from luggage_newton import environment
import entry_backend, attachment
for m in environment, entry_backend, attachment:
 print(m.__file__)
 assert Path(m.__file__).resolve().is_relative_to(root)
PY
```

## 单测和运行

用同一 Bash 会话操作。历史检查需要 `NEWTON_HISTORY`。只有装有 `paired_timing01/seed_1` 归档时才设置 `OBSERVATION_RETURN_REPLAY_ROOT`。两个历史碰撞夹具由 `test_uld_guard.py` 单独校验。

```bash
export G_INGRESS_TEST_MODE=installed
export NEWTON_HISTORY="$HOME/work/elfin_humble_ws/docs/status/evidence/newton-migration"
G="$PWD/src/luggage_gazebo/test"
T="$PWD/src/luggage_perception/test $PWD/src/luggage_planning/test $G $S"
"$S/run.sh" /usr/bin/python3 -m pytest -q -rs -o "pythonpath=$T" \
  src/luggage_newton/test/test_{bundle_install,truth_pickup,uld_guard}.py \
  "$G"/test_{entry_surface_views,entry_view_intent,operation_observation_motion,operation_entry_survey,operation_sim_driver}.py \
  "$S"/test_{simulation,accept_simulation,chain_planes,chain_timing,chain_execution,check_drop}.py \
  src/luggage_planning/test/test_return_observation.py
"$S/run.sh" /usr/bin/python3 -m pytest -q -rs -p no:launch_testing -p no:launch_ros \
  -o "pythonpath=$T $PWD/src/luggage_mapping/test $PWD/src/luggage_decision_core/test" \
  "$S/test_verify_live_decision.py" \
  src/luggage_planning/test/test_{operation_support_coverage,production_nodes,preparation_refresh}.py \
  src/luggage_decision_core/test/test_{operation_ratios,calibrated_floor,stack_direction_boundary,stack_direction_dto}.py
```

第二组只跑离线决策测试。ROS launch 自动收集插件会导入同级的历史 `test_packing_n2.py`，触发基线已有的 `ranking_id` 导入错误。仅在这组显式指定的 Python 测试关闭两个收集插件。第一组和所有实跑不受影响。

另测工作进程协议时，确认仿真已退出且锁可用，单独运行以下测试。

```bash
ELFIN_TEST_ASSETS="$ASSETS" ELFIN_TEST_NEWTON_PYTHON="$PY" \
  flock "$LOCK" "$S/run.sh" /usr/bin/python3 -m pytest -q -rs \
  -p no:launch_ros -p no:launch_testing -o "pythonpath=$T" \
  src/luggage_newton/test/test_environment.py
```

每次只启动一个世界。遵守[生命周期](../../.cursor/rules/sim-lifecycle.mdc)和[证据规则](../../.cursor/rules/debug-evidence.mdc)。下面的函数每次选一项，在同一域另行记录 `/clock` 发布数。若存在旧任务或其他人的 GPU 计算，排队等候。启动前 0、运行中 1、退出后 0 才能继续。入口在退出时调用 `scripts/stop_sim.sh --owned-pgid`，仅清理本次拥有的进程组。保留失败目录，重试另建目录。不要在 `world/` 内生成复核文件。

```bash
run_installed_simulation_case() (
  set -eo pipefail
  local id="$1" engine=mujoco steps=40000 boxes=1
  local run="$D/${2:-$1}" probe="$D/${2:-$1}" args=() rc=0
  export ROS_DOMAIN_ID=88
  case "$id" in
    M0|I0) args=(--newton-arm --newton-cycle --newton-sensors both) ;;
    M1|I1) steps=100; probe="$run-resources" ;;
    M2|M3|M4)
      if [[ "$id" != M3 ]]; then boxes=2; fi
      steps=$((60000 * boxes))
      args=(--newton-arm --newton-cycle --newton-sensors both --start
            --sim-pickup-truth --box-count "$boxes")
      if [[ "$id" == M2 ]]; then
        args+=(--entry-survey-config "$S/config/entry_survey_surface.json")
      fi ;;
    G0) engine=gazebo; export ROS_DOMAIN_ID=7
        args=(--semantic-deps "$LUGGAGE_SEMANTIC_PYDEPS"); probe="$run-resources" ;;
    *) exit 2 ;;
  esac
  if [[ "$id" == I* ]]; then engine=isaaclab; fi
  if [[ "$id" != G0 ]]; then
    args+=(--newton-assets "$ASSETS" --newton-dt-ms 10 --newton-clock-steps "$steps")
  fi
  exec 9>"$LOCK"
  flock 9
  test ! -e "$run"
  test ! -e "$probe"
  test ! -e "$run.done"
  test ! -e /tmp/elfin_humble_sim.pid
  if pgrep -af '^([^ ]*/)?(ros2 launch luggage_gazebo|ign gazebo|gz sim|ros_gz_bridge|parameter_bridge|clock_bridge|camera_bridge|move_group)|^/[^ ]*/python3 .*luggage_newton.bridge'; then exit 75; fi
  nvidia-smi --query-compute-apps=pid,name --format=csv > "$run.gpu"
  test "$(wc -l < "$run.gpu")" -eq 1
  /usr/bin/python3 - "$run.done" > "$run.clock" <<'PY' &
from pathlib import Path
import rclpy, sys, time
rclpy.init()
node = rclpy.create_node('mainline_clock_check')
time.sleep(1)
last = None
while True:
    count = node.count_publishers('/clock')
    if count != last:
        print(time.monotonic(), count, flush=True)
        last = count
    if Path(sys.argv[1]).exists():
        break
    time.sleep(.02)
node.destroy_node()
rclpy.shutdown()
PY
  watcher=$!
  trap 'touch "$run.done"; wait "$watcher"' EXIT
  sleep 2
  test "$(awk 'END{print $2}' "$run.clock")" = 0
  /usr/bin/python3 "$S/resource_probe.py" "$probe" \
    "$S/run.sh" /usr/bin/python3 "$S/simulation.py" --sim-engine "$engine" \
    --domain "$ROS_DOMAIN_ID" "${args[@]}" --evidence "$run/world" \
    --build-receipt "$D/build/manifest.json" || rc=$?
  sleep 2
  test ! -e /tmp/elfin_humble_sim.pid
  jq -e '.teardown_exit_code==0 and .residuals_after==[]' "$run/world/manifest.json"
  test "$(awk '{print $2}' "$run.clock" | paste -sd,)" = 0,1,0
  "$S/run.sh" /usr/bin/python3 "$S/accept_simulation.py" "$run/world" \
    --output "$run/recheck.json" || rc=1
  cmp "$run/world/acceptance.json" "$run/recheck.json"
  case "$id" in
    M1|I1) "$S/run.sh" /usr/bin/python3 "$S/check_drop.py" "$run/world" > "$run/drop.json" ;;
    M2|M3|M4)
      "$S/run.sh" /usr/bin/python3 "$S/chain_timing.py" "$run" > "$run/chain.json" || rc=1
      jq -e --argjson count "$boxes" '.mode=="environment_pickup_truth" and .verdict=="PASS" and (.boxes|length)==$count' "$run/chain.json" ;;
  esac
  jq -e '.capture_ok and .process.exit==0 and .process.residuals==[]' "$probe/summary.json"
  exit "$rc"
)
for id in M0 M1 M2 M3 M4 I0 I1 G0; do
  run_installed_simulation_case "$id"
done
# 单独复跑时保留原目录，另用新名称。例如 run_installed_simulation_case M2 M2retry
```

### 取证与计时

- `world/manifest.json`、`evidence.json` 和 `acceptance.json` 对应运行身份、文件封存及原判。独立复算必须逐字节一致，同时核对原判、原进程退出码和清场。对比一致也可能复现失败。
- `world/operation/driver` 保留实际 MoveGroup、ExecuteTrajectory、六段下发、回位障碍添加及删除回执。用 `world/operation/prepare/cpp/<请求摘要>/` 查看原始策略输入与候选，通过 `boundaries.jsonl` 查找地图分页与认证记录。
- `chain.json` 的 `prepare_wall_s` 只计成功 Prepare。真值到释放以取用状态的接收时刻和对应解除回执的墙钟为界，仿真秒另列。箱周期包括观察、准备、执行和回位。完整进程还包括启动、补扫、清场和内置验收。外部独立复核另计。各段有包含关系，不能相加。失败时已完成前缀仅供排错。
- 每 100 ms 采样一次进程树。CPU 为累积 CPU 时间除以采样时长，单核满载为 100%。RSS 与显存为进程树采样峰值，GPU 利用率为整卡采样均值。漏采和 `capture_ok=false` 需单列。运行速度与历史性能预算仅作诊断。
- 失败时从首错回查关节与目标姿态、碰撞点、传感器帧、地图及动作。临时副本可做删改负例。原始失败和撤回证据保留，修复后换目录重跑。

## 2026-12-19 评审记录

以下目录简写对应索引中的 `roots`。原始记录保留在各自工作树的证据区。PR3 实跑提交为 `72a97e94`，PR4 只追加文档和索引。检查二者差异可用 `git diff --name-status 72a97e94..integration/sim-mainline-pr4-final`。早期 `integration/sim-mainline-pr3` 和 `integration/sim-mainline-pr4` 只保留中间试验，评审取两个带 `-final` 的分支。

### 基线与故障回查

- `ref` 为参考安装。M0、M1、I0、I1 的进程分别用时 21.03、3.91、35.65、14.52 s。旧落地判定只证明完成运行。按相同原面重新检查 M1 和 I1 时测到 3.788、3.868 mm 最大地板穿入，见 `final/reference-floors.log`。`pr1b` 两项落地均通过新检查。
- `old/mj1` 补扫时第 4491 步吸盘面板与 ULD 相交。`old/isaac1` 放后回位第 21073 步雷达支架与 ULD 相交。两条原路径上一帧的实测间隙分别为 0.961、0.379 mm。到故障帧时，实际关节和目标关节在原网格上都得到零距离，规划网格仍分别报告 1.298、1.649 mm。见 `final/final-window-{mj1,isaac1}.log` 和 `src/luggage_newton/test/test_uld_guard.py`。历史失败只作共同路径检查，不能当作成功工时对照。
- `old/truthmj6` 和 `old/truthmj7` 的历史单、双箱进程用时 266.26 和 429.69 s。两次首箱均只尝试一次，执行请求往返用时分别为 177.52、175.72 s。旧版本未记录新增原面检查的耗时。版本、候选和入场路径有差异，不能据此计算同工作量加速比。`pr2` 两个失败双箱的首箱都尝试一次，M2 和 M4 的首箱原面检查分别用时 38.72、56.25 s，执行往返分别为 140.36、183.75 s。首箱周期、检查次数和通过候选最小间隙见索引的 `first_box`。
- `pr2/M2`、`pr2/M4` 在次箱尚未静稳时采样，吸附拒绝。`pr3/M2` 在修复后完成两箱，实际补扫四个视角，首箱回位拦下一条相交候选并成功重选。该轮 M3、M4 已执行完毕，原验收因回位时分别出现 6、3 个完整空扫而失败。只读诊断复算通过，旧判定不变。
- `final/M2` 首次实跑在完成四次补扫和首箱后，次箱于第 44618 步吸附，最后记录到第 44917 步。复核时地图版本依次为 5628、5628、5707、5806。最后一次出现 `release_envelope_volume_occupied`，支撑率仍为 1。用 `final/m2-blocker.py` 读取相应执行目录的 ReadCells 原始分页，以原容差复算释放包络。唯一相交占用体素的索引为 (0, 69, 14)，中心在 `container_link` 的 (−0.735, 0.405, 0.820) m。该体素的证据为传感器来源，log odds 从 −2.00003 变成 +0.54187。此处保留实时复核的拒绝，不能认定为误报。未改变未知区、包络、超时或放置规则。
- `final/M2retry` 保持安装、参数和四视角配置相同，运行目录独立。配置摘要包含输出路径，因此比较时只剔除 `operation_run_dir` 与命令行 `--evidence` 的路径值，原摘要逐项保留。首箱目标相同，次箱的 Prepare 地图分别为 5564 与 4777，策略自主选择的箱心 X 从 −0.450 m 变成 −0.420 m，Y 同为 0.235 m。新释放包络的最小 X 为 −0.705 m。版本 5001 时同一体素仍占用，最大 X 为 −0.725 m，两者相隔约 20 mm。详见 `final/m2-repeat-blocker.log`。两轮感知输入不同，不能将这次落点变化归因于单一体素。首次运行仍然失败，后续需追溯边界回波与地图刷新时序。

原始 M2 进程非零退出，`capture_ok=false`，记录了 4922 个资源样本，漏采计数为 0。成本只作排错，首箱仅保留未签收前缀。其他成功运行按各自 ID 单独核对，时间不作合入依据。

### 冻结版本实跑

进程墙钟包含启动到退出，含内置验收。步进运行的世界步长为 10 ms。G0 为 Gazebo 启动。M0 与 I0 只运行到就绪，M1 与 I1 各跑 100 步自由下落。M2 开四视角补扫，M3、M4 使用默认观察。采样峰值为进程树 RSS 和进程显存。GPU 列为整卡均值。

| 案例 | 原验收 | 墙钟 s | CPU % | RSS MiB | 显存 MiB | GPU % | 样本 / 漏采 | 退出码 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| M0 | PASS | 20.63 | 194.2 | 6021.0 | 1058.0 | 4.3 | 206 / 0 | 0 |
| M1 | PASS | 4.11 | 39.9 | 245.2 | 0.0 | 4.0 | 41 / 0 | 0 |
| M2 | FAIL | 492.86 | 433.9 | 4919.3 | 0.0 | 4.0 | 4922 / 0 | 1 |
| M3 | PASS | 316.03 | 422.2 | 4920.0 | 0.0 | 4.0 | 3156 / 0 | 0 |
| M4 | PASS | 591.50 | 417.5 | 5090.4 | 0.0 | 4.1 | 5907 / 0 | 0 |
| I0 | PASS | 30.94 | 171.0 | 7782.1 | 1696.2 | 2.7 | 309 / 0 | 0 |
| I1 | PASS | 14.72 | 85.0 | 2009.3 | 638.2 | 4.3 | 147 / 0 | 0 |
| G0 | PASS | 34.54 | 112.3 | 5522.7 | 1903.7 | 4.6 | 345 / 0 | 0 |
| M2retry | PASS | 591.40 | 419.4 | 5046.4 | 0.0 | 2.8 | 5906 / 0 | 0 |

### 成功运行的逐箱结果

时间单位为墙钟秒，仿真秒单列。每箱均由一次完整六段操作落地，代次 1、3 属于同一世界。持箱最小间隙取实际样本，包含接近释放时的间隙，与 ULD 手臂和工具的路径检查分别统计。

| 运行 / 箱 | 地图 | 候选尝试 | 认证采样 | Prepare | 真值至释放 | 同段仿真秒 | 箱周期 | 最小持箱间隙 mm | 末态位置误差 mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| M3 / 1 | 271 | 1 | 6992 | 5.89 | 168.25 | 160.20 | 268.80 | 50.000 | 2.030 |
| M4 / 1 | 264 | 7 | 7182 | 6.94 | 173.54 | 165.15 | 278.01 | 10.000 | 1.443 |
| M4 / 2 | 4402 | 1 | 5141 | 3.62 | 159.21 | 146.30 | 258.26 | 16.573 | 2.030 |
| M2retry / 1 | 1521 | 1 | 7069 | 4.10 | 152.36 | 144.82 | 223.98 | 50.000 | 2.030 |
| M2retry / 2 | 4777 | 1 | 5126 | 3.45 | 158.70 | 145.85 | 257.59 | 16.573 | 2.030 |

| 运行 / 箱 | 目标箱心 xyz，m | 偏航 ° | 支撑率 / 放后覆盖率 | 目标覆盖片 / 全图有向片 | 等高分区 | 回位已放箱 / OCC 对象 | 末窗最少地板接触点 |
|---|---|---:|---:|---:|---:|---:|---:|
| M3 / 1 | -0.450, -0.705, 0.655 | 180 | 1.000 / 0.808 | 16 / 0 | 79 | 1 / 632 | 4 |
| M4 / 1 | -0.450, -0.765, 0.655 | 180 | 1.000 / 0.813 | 18 / 0 | 92 | 1 / 573 | 4 |
| M4 / 2 | -0.420, 0.255, 0.655 | 180 | 1.000 / 0.816 | 8 / 22 | 97 | 2 / 441 | 4 |
| M2retry / 1 | -0.450, -0.765, 0.655 | 180 | 1.000 / 0.811 | 13 / 0 | 59 | 1 / 280 | 4 |
| M2retry / 2 | -0.420, 0.235, 0.655 | 180 | 1.000 / 0.818 | 2 / 0 | 85 | 2 / 450 | 4 |

- M3 共 2738 帧 LiDAR，其中完整空扫 0 帧。原面路径复核 9 次，共 66.87 s，拒绝 0 次。
- M4 共 5150 帧 LiDAR，其中完整空扫 3 帧。原面路径复核 16 次，共 120.09 s，拒绝 0 次。次箱期间首箱最大水平和竖向漂移为 0.000001、0.000000 mm。次箱地图的 0.790 m 等高区中，有 454 列位于首箱投影内。
- M2retry 共 5206 帧 LiDAR，其中完整空扫 46 帧。原面路径复核 19 次，共 109.75 s，拒绝 0 次。次箱期间首箱最大水平和竖向漂移为 0.000001、0.000000 mm。次箱地图的 0.790 m 等高区中，有 446 列位于首箱投影内。

M2retry 首箱回位的手臂及工具对 ULD 最小采样间隙为 1.527 mm。M2 首轮首箱回位则实际拒绝过一个相交候选，重选后的间隙为 8.670 mm。这两项发生在放后回位，和持箱间隙单独判读。M2retry 的次箱地图有首箱等高区域，但没有带测量方向的支撑片，M4 次箱有 22 个全图有向片。二者都选了标定地板。不能由等高区推断上层具有可承载方向。

### 安装、反例与清场

最终矩阵九次启动分别记录了唯一仿真时钟的建立与退出，发布数依次为 0、1、0。清场后无所属残留，原验收和独立复核逐字节一致，包括首次 M2 的失败。另有两次预检负例未启动世界。索引共 31 个不同的运行 ID，含本轮、历史与中间版本。

| 检查 | 结论 | 原件及边界 |
|---|---|---|
| 21 包重建和安装 | PASS | `final/build/manifest.json` 与 `final/install-check.json`，449 项检查，构建 249.44 s。进程树 CPU 319.49%，峰值 RSS 6162.49 MiB，采样显存 0 MiB。构建时未发现并发改动 |
| 隔离导入 | PASS | `final/isolated.log`，分别检查系统解释器的安装前缀和独立解释器的工作进程包 |
| 安装及动作测试 | PASS | `final/finalsuite.log` 289 项通过，`final/extra4.log` 158 项通过。包括删除副本绑定文件、真值开关、默认等待、原面危险路径、释放与漂移负例 |
| 工作进程交接 | PASS | `final/handoff.log`，MuJoCo 与 Isaac Lab 的单箱和双箱工作进程在 5、10 ms 各运行一次，共 8 项通过。仅验证交接协议，使用源码工作进程，不计入安装端完整装载 |
| 额外历史传输夹具 | BLOCKED | 跳过 1 项。历史 `o_three_box_12` 仅有清单和结果，缺少对应 `driver/0108_*`、`0109_*` 与 `paired_timing01/seed_1/timed_0.cdr`。本批两个指定历史窗口均已复现 |
| 启动前拒绝 | PASS | `final/asset-negative` 与 `final/stale-negative`。替换资产摘要、传入 PR2 旧构建分别被拒绝，进程未启动世界，时钟发布数始终为零 |
| 回位障碍生命周期 | PASS | `final/return-scenes.py` 复算实际下发前后和场景增删回执。M4 两次回位分别保留 1、2 个已放箱和 ULD，临时加入 573、441 个观察障碍，完成后只移除本次加的对象 |
| 证据错配 | PASS | `final/check-copy-m4.log`。临时副本错用首箱地图、修改搬运轨迹结点、替换观察下发轨迹，均被拒绝。恢复后再验通过 |
| MuJoCo 和 Isaac Lab 单箱下落 | PASS | `final/{M1,I1}/drop.json`。分别下落 51.364、50.112 mm，100 个宏步中最大原面穿入 0.002628、0.000063 mm。末窗最少 4、31 个地板接触点 |
| Gazebo 启动 | PASS | `final/G0/world/acceptance.json`，只验迁移就绪。步进引擎的资产与构建字段在 Gazebo 回执中不适用 |
| 生产合入 | BLOCKED | 待项目负责人确认 PR0 与 PR1 至 PR4。保留补扫运行的拒绝和重试，评审时单列重复性风险 |

### 复核本机原件

在实测版本的工作树执行以下命令。原验收与复核逐字节比对。回位检查从执行回执重建物体集合，证据错配检查仅写临时副本。核对索引时按实际运行 ID 处理。保留原失败及其非零退出码。

```bash
cd /tmp/elfin-sim-mainline-final
source scripts/setup/env.sh
set -eo pipefail
S="$PWD/scripts/production"
D="$PWD/docs/status/evidence/sim-mainline/run.0Wqwrf26"
test "$(git rev-parse HEAD)" = "$(cat "$D/revision.txt")"
for id in M0 M1 M2 M3 M4 I0 I1 G0 M2retry; do
    run="$D/$id"
    cmp "$run/world/acceptance.json" "$run/recheck.json"
    sha256sum "$run/world/acceptance.json"
    jq '{run_id,revision,mode,verdict,first_failure}' "$run/recheck.json"
done
"$S/run.sh" /usr/bin/python3 "$D/m2-blocker.py" "$D/M2"
"$S/run.sh" /usr/bin/python3 "$D/m2-repeat-blocker.py" "$D/M2retry"
"$S/run.sh" /usr/bin/python3 "$D/return-scenes.py" "$D/M4" | cmp - "$D/M4/return.json"
"$S/run.sh" /usr/bin/python3 -c 'import runpy,sys; sys.path.insert(0,sys.argv.pop(1)); runpy.run_path(sys.argv.pop(1),run_name="__main__")' "$S" "$D/check-copy.py" "$D/M4/world"
```

### 合入和撤回

- 先检查 `git status --porcelain` 和 `git rev-parse master`。本次主工作树仍有计划、审计资料等未跟踪项，未对其执行清理。执行合入前需确认这些文件的归属及主树状态。主线前移或运行代码有变时，在新候选上重建并重新跑受影响项。
- 在评审确认后按 PR1、PR2、PR3、PR4 的顺序合入。遇到回归时先阻止继续启动，按所属进程组清场，封存失败 ID 及日志。按依赖逆序撤回受影响提交，重新安装并复测。不要覆写历史运行、原始网格或其他工作树。
- 后续任务分别处理二层叠放及支撑方向、MuJoCo 原 STL 逐箱冲量和容量、实机录包三层对齐、Isaac Lab 训练。当前独立冲量阶段为 `NOT_APPLICABLE`。本批不包含 YOLO 精度、真实 LiDAR 一致性、二层承重、完整物理资格或训练性能。
