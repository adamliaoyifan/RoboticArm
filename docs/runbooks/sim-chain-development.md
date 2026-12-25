# MuJoCo 仿真链路开发与复核

R2 的生产仿真入口只有 [simulation.py](../../scripts/production/simulation.py)，固定在 **ROS 2 域 88、仅本机通信**。手臂、作业循环和双传感器都启用时，默认只检查就绪。只有显式传入 `--start` 才允许执行装箱作业。以下命令分开执行，每次只选一项，上一轮清场后再开始下一轮。

[生产入口说明](../../scripts/production/SIMULATION.md)列出参数、证据格式和历史回放工具。[编排契约](../architecture/production_orchestration.md)规定准入、交接与终止条件。文末的旧版评审记录只供查证，不代表 R2 实跑结果。

## 重建

从仓库根目录开始，在同一个 Bash 会话中操作。退出 conda，使用干净版本和独立的生产安装。脚本使用标准 `build/`、`install/`、`log/` 路径，不自动选择其他工作区。先确认本地路径和依赖。需要 ROS 2 Humble、系统 `/usr/bin/python3` 的 MuJoCo、离线语义依赖及模型、通过校验的 S20 资产包和固定路径的独立解释器。采样示例还需要 NVML、`nvidia-smi`、`psutil` 和 `jq`。

`--newton-python` 和 `--newton-assets` 绑定 S20 正向运动学、控制反馈和安装夹具。独立解释器保留 Newton 1.6.1 与 Warp 1.17.0。构建时用物理进程相同的环境核对 MuJoCo 的 Python 模块和动态库。旧仿真包残留会中止构建或启动。换用空的 `build/` 和 `install/`，保留历史录制依赖的前缀。资产导出和缺少本机 YOLO、CLIP 权重时的 `--semantic-assets-source` 用法见[构建说明](../../scripts/production/SIMULATION.md#build-and-select-the-installed-fixture)。

```bash
source scripts/setup/env.sh
set -eo pipefail
test -z "${CONDA_PREFIX:-}"
test -z "$(git status --porcelain)"
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ELFIN_LIDAR_RAY_TIMING=per_ray ELFIN_LIDAR_GEOMETRY=double
export LUGGAGE_SEMANTIC_PYDEPS="$PWD/third_party/python/pydeps-frozen"
S="$PWD/scripts/production"
ASSETS="$HOME/.local/share/elfin-assets/newton/a5-492adf93-v1"
PY="$HOME/.local/share/elfin-envs/packing-pe-merged/bin/python3.12"
LOCK=/tmp/elfin-contact-lidar-policy-gpu.lock
PROFILE="$S/config/observed_cpp_vertical.yaml"
test -x "$PY"
test -f "$ASSETS/manifest.json"
test -f "$LUGGAGE_SEMANTIC_PYDEPS/DEPLOYED.json"
mkdir -p docs/status/evidence/sim-mainline
D=$(mktemp -d "$PWD/docs/status/evidence/sim-mainline/run.XXXXXXXX")
git rev-parse HEAD > "$D/revision.txt"
"$S/build.sh" --newton-python "$PY" --newton-assets "$ASSETS" --evidence "$D/build"
source scripts/setup/env.sh
BUILD="$D/build/manifest.json"
"$S/run.sh" /usr/bin/python3 "$S/check_install.py" --output "$D/install-check.json"
jq -e --arg revision "$(git rev-parse HEAD)" \
  '.passed and .revision==$revision and .dirty==[] and .concurrent_changes==[]' "$BUILD"
jq -e '.passed' "$D/install-check.json"
```

版本、安装副本、控制文件、运行脚本或资产变动后重新生成匹配的构建回执。保留旧版安装和失败记录，复核时沿用各自的原始路径。用 `-I` 核实导入来源，系统解释器只额外加入本次安装、ROS 和入口脚本，工作进程只额外加入已安装的 `_bundle` 子目录。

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

## 离线测试

测试通过 `run.sh` 使用本次安装。仅将测试辅助模块和生产入口加入测试查找路径。按实际归档设置 `NEWTON_HISTORY`，缺少归档时保持未设置并单列跳过项。只有备齐 `paired_timing01/seed_1` 时才设置 `OBSERVATION_RETURN_REPLAY_ROOT`。`test_uld_guard.py` 使用指定资产和两个历史碰撞窗口。关闭 ROS launch 自动收集插件，避免导入无关的历史测试。以下命令不启动真实世界。

```bash
export G_INGRESS_TEST_MODE=installed
R="$PWD/src/luggage_sim_runtime/test"
T="$PWD/src/luggage_perception/test $PWD/src/luggage_planning/test $PWD/src/luggage_mapping/test $R $S $PWD/src/luggage_decision_core/test"
"$S/run.sh" /usr/bin/python3 -m pytest -q -rs -p no:launch_testing -p no:launch_ros \
  -o "pythonpath=$T" \
  src/luggage_newton/test/test_{bundle_install,truth_pickup,uld_guard,operation}.py \
  "$R"/test_{entry_surface_views,entry_view_intent,operation_observation_motion,operation_entry_survey,operation_sim_driver,driver_workload}.py \
  "$S"/test_{rehearsal,simulation,simulation_saturation,accept_simulation,newton_clock,chain_planes,chain_timing,chain_execution,check_drop}.py \
  src/luggage_planning/test/test_return_observation.py
"$S/run.sh" /usr/bin/python3 -m pytest -q -rs -p no:launch_testing -p no:launch_ros \
  -o "pythonpath=$T" "$S/test_verify_live_decision.py" \
  src/luggage_planning/test/test_{operation_support_coverage,production_nodes,preparation_refresh}.py \
  src/luggage_decision_core/test/test_{operation_ratios,calibrated_floor,stack_direction_boundary,stack_direction_dto}.py
```

工作进程交接测试另有实时依赖，不能计入上述离线结果。独立研究夹具和旧清单只证明对应组件或历史窗口。安装路径、实际启动和物理链路需分别取证。

## 准备与清场

遵守[生命周期](../../.cursor/rules/sim-lifecycle.mdc)和[证据规则](../../.cursor/rules/debug-evidence.mdc)。先核实机器使用者、GPU、桥接与驱动进程、`/tmp/elfin_humble_sim.pid` 和本机域 88 的 `/clock`。已有任务时排队。每次使用全新目录。记录时钟发布数，启动前 0、运行中 1、退出后 0。运行器独占世界，拒绝其他时钟、控制或执行所有者。

正常结束由 `simulation.py` 负责。中断时只通知拥有该轮的前台运行器一次，等待驱动关闭记录和运行器执行 `scripts/stop_sim.sh --owned-pgid`。该工具只处理本轮独立进程组，按 INT、TERM、KILL 顺序升级。只有确认遗留任务归自己所有时，才用 `scripts/stop_sim.sh` 按 pidfile 清理。它检查活动组长的 MuJoCo 桥接身份，只删除匹配的 pidfile。无 pidfile 时不选任何目标。核对 `teardown.log`、`teardown_exit_code=0`、`residuals_after=[]`、驱动退出、pidfile 消失和时钟归零，缺一项先查明原因。禁止按进程名批量清理。

### 一次无动作就绪检查

```bash
flock -n "$LOCK" "$S/run.sh" /usr/bin/python3 "$S/rehearsal.py" \
  --domain 88 --newton-assets "$ASSETS" --newton-clock-steps 40000 \
  --profile-config "$PROFILE" --build-receipt "$BUILD" --evidence "$D/rehearsal" \
  --wall-time-s 600 --cleanup-time-s 90
jq -e '.outcome=="STARTUP_READY" and .attempt_count==1 and .scored_units==0' "$D/rehearsal/summary.json"
```

协调器固定使用手臂、作业循环和双传感器，不接受作业授权参数。它只执行一次，启动探针在原截止时间内重复只读查询。核对 `identity.json`、`attempt01.log` 和 `attempt01/` 的封存回执。控制器响应、实际启动、驱动 `READY_ONLY` 和无运动记录须一致。超时或中断后仅给本轮运行器清场时间，迟到的成功不能通过。`CLEANUP_INCOMPLETE` 要求检查遗留进程。就绪结果不计装箱。

## 单次运行与采样

以下函数在独立的全新子目录收集资源和时钟，`world/` 仅由运行器和内置判定器写入。先定义函数。参数一是工作负载，参数二可指定新的证据目录名。函数只接受表中的工作负载，绝不批量启动。`M0` 是直接就绪检查，与上面的协调器是两次独立运行。

| 名称 | 本轮内容 | 期望验收模式 |
|---|---|---|
| `M0` | 双传感器就绪，不授权动作 | `ready` |
| `M1` | 100 个 10 ms 宏步自由下落，另验落地 | `diagnostic` |
| `measured` | 显式启动，使用 RGB-D 实测取箱，默认一箱 | `environment_execution` |
| `M3` | 单箱真值取箱 | `environment_pickup_truth` |
| `M4` | 双箱真值取箱，默认入口观察 | `environment_pickup_truth` |
| `M2` | 双箱真值取箱，启用最多四视角的一次入场补扫 | `environment_pickup_truth` |
| `saturation` | 真值取箱，无箱数上限，等待下一箱 Prepare 拒绝 | `mujoco_saturation` |

```bash
run_installed_simulation_case() (
  set -eo pipefail
  local id="$1" run="$D/${2:-$1}" rc=0
  local -a graph=(--newton-arm --newton-cycle --newton-sensors both)
  local -a args=()
  case "$id" in
    M0) args=("${graph[@]}" --newton-clock-steps 40000) ;;
    M1) args=(--newton-clock-steps 100) ;;
    measured) args=("${graph[@]}" --start --newton-clock-steps 60000) ;;
    M3) args=("${graph[@]}" --start --sim-pickup-truth --newton-clock-steps 60000) ;;
    M2|M4)
      args=("${graph[@]}" --start --sim-pickup-truth --box-count 2 --newton-clock-steps 120000)
      if [[ "$id" == M2 ]]; then
        args+=(--entry-survey-config "$S/config/entry_survey_surface.json")
      fi ;;
    saturation) args=(--until-saturation --start --sim-pickup-truth) ;;
    *) exit 2 ;;
  esac
  exec 9>"$LOCK"
  flock -n 9
  test ! -e "$run"
  test ! -e "$run.done"
  test ! -e "$run.clock"
  test ! -e "$run.gpu"
  test ! -e /tmp/elfin_humble_sim.pid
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
  "$S/run.sh" /usr/bin/python3 "$S/resource_probe.py" "$run" \
    /usr/bin/python3 "$S/simulation.py" --domain 88 --newton-assets "$ASSETS" \
    --profile-config "$PROFILE" --newton-dt-ms 10 --build-receipt "$BUILD" \
    --evidence "$run/world" "${args[@]}" || rc=$?
  printf '%s\n' "$rc" > "$run/probe.exit"
  sleep 2
  test ! -e /tmp/elfin_humble_sim.pid
  test "$(awk '{print $2}' "$run.clock" | paste -sd,)" = 0,1,0
  jq -e '.teardown_exit_code==0 and .residuals_after==[]' "$run/world/manifest.json"
  jq -e '.engine=="mujoco" and .verdict=="PASS" and .exit_code==0' "$run/world/acceptance.json"
  jq -e '.capture_ok and .process.exit==0 and .process.residuals==[]' "$run/summary.json"
  exit "$rc"
)
```

例如，单独执行以下无动作案例。执行装箱需要主动选择带 `--start` 的分支。另一次运行使用新的名称，如 `run_installed_simulation_case M2 M2retry`。即使运行失败也保留 `process.json` 的原始退出码和 `probe.exit`，并排查 `console.log`、`summary.json`、`world/manifest.json` 和 `world/acceptance.json`。

```bash
run_installed_simulation_case M0
```

### 有界运行和饱和判定

- 实测取箱使用 RGB-D。真值取箱仅供仿真研究，来箱连续支撑并静稳 100 仿真毫秒后，从网格和姿态取得尺寸、位置、朝向和吸附面，跳过 YOLO。两条路径都使用 `observed-only` 和同一个 LiDAR 观测地图。真值验收要求扫描记录全程使用逐射线计时和双精度几何。未知体素保持阻挡。
- 有界作业默认一箱，显式 `--box-count N` 要求已授权且 N 为正整数。必须指定正的 `--newton-clock-steps`，默认宏步 10 ms，也支持 5 ms。已启动作业每箱最多 600 仿真秒。驱动墙钟预算按补扫和逐箱预算计算，有界真值作业默认加倍。显式 `--driver-timeout-s` 覆盖总驱动墙钟，必须为有限正数。
- `--until-saturation --start --sim-pickup-truth` 与 `--box-count` 互斥，自动选择手臂、循环和双传感器。`until_saturation=true`，`box_count` 和 `session_budget.boxes` 为空。世界从一个物体开始，每次来箱才扩充 MuJoCo 刚体和状态记录。已放箱继续参与物理计算。代次依次为 1、3、5，作业序号依次为 1、2、3。
- 无上限模式有两个各自默认 6 小时的看门狗。就绪后的驱动墙钟为 21,600 s，物理上限为 21,600 仿真秒，即 10 ms 下 2,160,000 步或 5 ms 下 4,320,000 步。两个覆盖参数独立生效，不延长逐箱、启动、无进展或清场期限。
- 只有连续装好 N 箱且 N 大于零，第 N+1 箱在执行前发生精确拒绝 `RuntimeError:PREPARE:CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES`，才进入饱和复核。保留驱动退出码 1、`INCOMPLETE`、`FAULT` 和完整失败后采集。该箱不得下发 Execute 或真空动作。外层 `SATURATION_CAPTURED` 只表示已捕获候选终点。
- 以运行器退出 0 和封存的 `mode=mujoco_saturation`、`verdict=PASS` 为准，复核 `checks.saturation` 的装箱数、拒绝序号、最小间隙、支撑、掉箱和覆盖结果。超时、计数终止、首箱拒绝、漏采、碰撞、跳箱、中断及其他故障都不算饱和。结论仅适用于本轮夹具、观测历史、策略和有限候选搜索，不能据此推断数学最大值或实机装载能力。

## 只读复核与保留

在装有匹配安装和资产的会话中设置 `CASE` 为已关闭的采样目录。下例复核 `M0`。输出目录始终位于原始 `world/` 之外。失败时也保存复核退出码，逐字节相同可能是复现了原失败。`accept_simulation.py` 兼容历史引擎和旧格式，只读复核不启动世界。早于封存机制且没有原判的归档省略 `cmp`，不要补造原始回执。

```bash
CASE="$D/M0"
WORLD="$CASE/world"
REVIEW=$(mktemp -d "$D/review.XXXXXXXX")
rc=0
"$S/run.sh" /usr/bin/python3 "$S/accept_simulation.py" "$WORLD" --output "$REVIEW/recheck.json" || rc=$?
printf '%s\n' "$rc" > "$REVIEW/recheck.exit"
cmp "$WORLD/acceptance.json" "$REVIEW/recheck.json"
jq '{run_id,engine,revision,mode,verdict,first_failure,secondary_failures}' "$REVIEW/recheck.json"
test "$rc" -eq 0
```

对 `M1` 另跑落地检查。已执行作业可用 `chain_timing.py` 复核，输入 `world/` 的父级采样目录，保留原始判定和另算结果。下例分别要求已有 `M1` 和 `M4`。

```bash
"$S/run.sh" /usr/bin/python3 "$S/check_drop.py" "$D/M1/world" > "$REVIEW/drop.json"
"$S/run.sh" /usr/bin/python3 "$S/chain_timing.py" "$D/M4" --recheck > "$REVIEW/chain.json"
```

- 依次核对 `world/manifest.json`、`evidence.json`、`acceptance.json` 和 `operation/driver/manifest.json`。驱动的 MoveGroup、ExecuteTrajectory、六段下发、回位障碍增删、V2 终结和逐箱账本应能关联。`operation/prepare/cpp/<请求摘要>/` 保留策略输入与候选，`boundaries.jsonl` 记录地图分页与认证。
- 按原样保留 `steps.chunks/`、关闭回执、传感器索引和压缩块、时钟、故障触发及前后窗口。无上限及三箱以上运行在终端失败时最多等待 25 墙钟秒采足 5 仿真秒后窗。缺项、截断或不可回放时保留原始首错，不能转为成功。运行期间禁止向受监控的战役目录添加同级写入者。存储限制及恢复命令见[证据章节](../../scripts/production/SIMULATION.md#evidence-retention-and-replay)。
- `prepare_wall_s` 只计成功 Prepare。真值至释放以取用状态接收时刻和对应解除回执的墙钟为界，仿真秒另列。箱周期包括观察、准备、执行和回位。完整进程还包括启动、补扫、清场和内置验收。独立复核另计。各段有包含关系，不能相加。失败时已完成前缀仅供排错。
- 进程树约每 100 ms 采样一次。CPU 单核满载为 100%，RSS 与显存为进程树采样峰值，GPU 利用率为整卡采样均值。漏采和 `capture_ok=false` 需单列。资源与耗时仅作诊断。
- 从首错回查关节、目标姿态、碰撞点、传感器帧、地图及动作。删改负例只在临时副本上做。原始失败和撤回证据保留，修复后换目录重跑。

## 2026-12-19 交付边界（历史）

下述旧版引擎名称、案例编号、启动方式及验收结论只描述当时的冻结版本。当前运行使用上文 R2 入口。旧记录缺失的证据不能由新实跑补齐。

[决策和反例](sim-chain-decisions.tsv)记录每次改动依据。[本机运行索引](sim-chain-runs.json)按 `roots[root]/id` 定位原始目录。索引含原始 SHA、构建和资产摘要、封存摘要、启动命令所在文件及逐箱指标。路径在本机独立工作树下，删除工作树前先保全原件。仓库只提交小型摘要。

| 评审单元 | 范围 | 应先检查 |
|---|---|---|
| PR1，`2777ecb0..4af69587` | 共用运行时、安装、后端及落地核验 | 安装清单、求解器改动、默认超时与真值开关 |
| PR2，`4af69587..1633bd2f` | 补扫、回位及六段下发前原网格复核 | 两个历史窗口与 M2 实时拒绝重选，保留 MoveIt、OCC 和执行保护 |
| PR3，`1633bd2f..72a97e94` | 来箱稳定、感知绑定、逐箱交接与落稳 | M2、M3、M4 完整原判、独立复核及逐箱报告 |
| PR4，`72a97e94..integration/sim-mainline-pr4-final` | 复跑手册、实测索引与评审材料 | 运行源码不变。评审时用 `git diff --name-status` 复查 |

实际基线为本地 `master@2777ecb0`，包含原计划快照 `56b1c3ec` 之后的清理提交。参考树为 `feat/sim-chain-dev@f9d82f6d`。PR1 按必要目录整体提取，未逐条合入 237 个历史提交。保留 `luggage_newton.inputs.SCENE` 列出的 16 个场景模块、资源工具的 `resource_cases.py`、直接引用的设备和传感器代码与测试。排除两条研究分支的实验、历史数据、模型权重和独立硬件启动改动。构建仍需要本机离线资产。

| 当时的共用包 | 当时的用途 |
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

以下是实测版本的只读核对记录，仅在原始归档和相应版本齐备时适用。原验收与复核逐字节比对。回位检查从执行回执重建物体集合，证据错配检查仅写临时副本。核对索引时按实际运行 ID 处理。保留原失败及其非零退出码。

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

### 当时的合入和撤回约定（历史）

- 先检查 `git status --porcelain` 和 `git rev-parse master`。本次主工作树仍有计划、审计资料等未跟踪项，未对其执行清理。执行合入前需确认这些文件的归属及主树状态。主线前移或运行代码有变时，在新候选上重建并重新跑受影响项。
- 在评审确认后按 PR1、PR2、PR3、PR4 的顺序合入。遇到回归时先阻止继续启动，按所属进程组清场，封存失败 ID 及日志。按依赖逆序撤回受影响提交，重新安装并复测。不要覆写历史运行、原始网格或其他工作树。
- 后续任务分别处理二层叠放及支撑方向、MuJoCo 原 STL 逐箱冲量和容量、实机录包三层对齐、Isaac Lab 训练。当前独立冲量阶段为 `NOT_APPLICABLE`。本批不包含 YOLO 精度、真实 LiDAR 一致性、二层承重、完整物理资格或训练性能。
