# S20 与 Orin 启动速查

在仓库根目录运行 **`./deployment_ws/scripts/acceptance.sh`** 查看配对表。不带参数只显示帮助，无需加载 ROS。

每个终端先执行以下三行。双机要在各自的同版本仓库中运行，使用相同的 ROS 域、现场标定和地图配置。

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=7
A=./deployment_ws/scripts/acceptance.sh
```

两端用 `$A dds` 核对域 7、Fast DDS 和子网发现。验收脚本自动加载配置。手动检查话题时，先加载 ROS 工作区，再执行 `source deployment_ws/scripts/acceptance_dds.bash`。详见[双机 DDS 配置](../ACCEPTANCE.md#双机-dds-配置)。

## 选一种启动方式

| 当前情况 | 第一个终端 | 第二个终端 |
|---|---|---|
| Orin 单机，从空闲状态启动 | Orin 运行 `$A local` | 无需再启动感知 |
| Orin 单机，已用 `$A orin` 启动建图 | 保持已有感知运行 | Orin 运行 `$A local --plan-only` |
| 双机，各自启动 | 规划机运行 `$A plan` | Orin 运行 `$A orin` |
| 双机，规划机通过 SSH 联启 | 规划机运行 `$A plan --orin-host user@orin --orin-root /home/user/repo` | 无需再启动 Orin |
| 只检查 RGB-D、YOLO、Livox | Orin 运行 `$A sensors` | 可选 Web |

- 启动前确认工具空载，旧场景、执行器、其他 CPS 客户端和回放已退出。规划端负责唯一关节源、TF 和场景，无需单独开 `scene_hardware.launch.py`。
- `sensors` 不启动 OCC。切换到建图前先在原终端用 Ctrl+C 停止它。`orin` 启动感知和 OCC，收到关节反馈与 TF 后才能正常融合。只有 `orin` 时出现 `JOINT_GAP`，先检查规划端。
- `local`、`plan`、`orin` 和 `sensors` 支持 `--dry-run`。例如 `$A local --plan-only --preflight` 检查复用模式的发布者冲突，不连接设备。
- 只读预览不会发送机械臂动作。结束时先停止录制，再在各自启动终端按 Ctrl+C。复用模式退出规划端会保留独立启动的感知。

## 退出和残留清理

正常退出在启动终端按一次 Ctrl+C，等待退出日志。也可以在同一台机器的另一终端设置上面的 `A` 和 ROS 域，按需选用以下命令。

| 命令 | 作用 |
|---|---|
| `$A status` | 查看角色、启动时间、PID/PGID、成员 PID，以及本机常见进程和端口占用 |
| `$A stop web` | 只退出本次工作树和域内的所有 Web 查看器 |
| `$A stop local` | 退出单机联启的整组规划、场景、感知和 OCC |
| `$A stop plan` | 退出规划端，包括 `local --plan-only`，保留独立的 `orin` |
| `$A stop` | 退出所有登记任务，先停录制，再停 Web、规划和感知 |
| `$A cleanup` | 只回收管理进程已经退出的登记任务，跳过运行中的任务 |

三个命令都可指定角色 `record`、`web`、`plan`、`local`、`orin`、`sensors`。退出后用 `$A status` 复核。SSH 联启或分机运行时，分别在两台主机上检查。

登记范围由本机用户、仓库实际路径和 `ROS_DOMAIN_ID` 决定。各终端需共用同一状态目录，默认在 `~/.local/state/roboticarm` 下，设置了 `XDG_STATE_HOME` 时使用该目录下的 `roboticarm`。上述入口及直接使用 `orin_plan.sh`、`orin_perception.sh`、`perception_web.sh` 新启的任务会自动登记。旧进程和手动启动的 `ros2 launch` 请回原终端退出。未纳管提示和端口信息覆盖本机，可能包含其他 ROS 域。脚本不会凭名称或端口杀进程。

管理进程向启动器转发一次 SIGINT，最多等待 22 秒。对仍携带本次会话标记的残留进程发送 SIGTERM，4 秒后仍未退出才发送 SIGKILL，再等待 2 秒。强制终止可能导致录制不完整。退出后检查 Web 监听端口或 Livox 默认 UDP 56301、56401，仍被占用时先核对占用者。清除了环境标记的外部进程无法自动回收。

## 另开终端查看或录制

| 用途 | 命令 |
|---|---|
| Orin 本机网页 | `$A web --port 8788`，浏览器访问 <http://127.0.0.1:8788> |
| 规划机检查整条链路 | `$A check` |
| 只检查 S20 与规划服务 | `$A check --s20-only` |
| 查看可选话题 | `$A record --list` |
| 全量 MCAP，含隐藏话题 | `$A record --topics all`，见[录制速查](../README.md#常用命令) |
| Orin 录制已有数据 | `$A record --topics acceptance` |

## 版本和旧入口

远端 `origin/master` 在 `92a764a0` 已有 `plan`、`orin`、`check`、`record`。此工作树扩展了 `local`、`web`、`sensors` 和无参数帮助。跨版本时先核对本机 `acceptance.sh --help`。

| 原有入口 | 用途 |
|---|---|
| `orin_plan.sh`、`orin_plan.sh --plan-only` | 对应 `local`、`local --plan-only` |
| `orin_perception.sh` | 底层传感器启动。验收用 `orin`，会同时指定建图、现场标定和吸取域输出 |
| `perception_web.sh` | 对应 `web`，只订阅和读取快照 |
| `record.sh`、`recording/`、`record_*.sh` | 录制及回灌工具，部分模式会启动驱动或执行器 |
| `hardware_pick*.sh`、`run_*.sh`、`test_elfin_waypoint.sh` | 专项调试和执行脚本，不用于只读验收配对 |
| `check_gate*.py`、`check_site.py`、`dump_observe_pose.sh` | 历史检查及现场采样工具 |
| `setup_livox_driver.sh`、`build_livox_humble_sdk.sh` | Jazzy 驱动安装、Humble 共享库重建，日常启动无需运行 |
| `env_jazzy_real.sh`、`perception_site.sh` | 其他部署环境入口，不要叠加到 Orin Humble 终端 |

完整检查标准、SSH 要求和安装步骤见[验收手册](../ACCEPTANCE.md)。
