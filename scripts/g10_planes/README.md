# G7 放置回灌

[感知与实机闭环进展](P3_PROGRESS.md) · [四姿态交互](four_poses/README.md) · [高程初版](elevation/README.md) · [纯 LiDAR 诊断](lidar/README.md) · [夹具准备](lidar/fixture/README.md)

下文的 R1948 报告沿用直立候选基线。四姿态目录和纯雷达回放有各自的输入与独立入口。

用 [replay_r1948.sh](replay_r1948.sh) 比较同一份 R1948 预扫描下两箱的放置候选。脚本恢复原生地图，读取两份检测帧，在内存中比较 P3 的两种修订，并保留 P1 对照。全程离线，无需启动 ROS 节点、Gazebo 或机械臂。

[架构图](../../docs/diagrams/g7-r1948.svg) · [只读选面流程](f06g/README.md) · [算法与评分](f06a/README.md)

## 构建当前分支

从仓库根目录运行。使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。先按[依赖说明](../../README.md#workspace)准备环境。回灌需要 Bash、Git、GNU coreutils、g++、OctoMap、OpenSSL、yaml-cpp、NumPy、SciPy、PyYAML、Bubblewrap 和 taskset。隔离进程需能使用 CPU 2 和 3。用普通 colcon 安装，隔离进程只挂载安装目录中的包，不跟随指向源码的安装链接。

在未加载其他工作区的新终端执行一次构建。切换代码版本后重新构建。

```bash
source scripts/setup/env.sh
export CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build --base-paths src --packages-up-to luggage_planning \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
```

## 在归档机上运行

```bash
./scripts/g10_planes/replay_r1948.sh
```

脚本在第一行打印本次目录。默认位置为 `docs/status/evidence/g7-r1948/r1948-时间-随机后缀/`。用 `--output-root DIR` 指定其他父目录。每次运行都创建新目录，失败时也保留日志和已有产物。

| 归档机上的来源 | 用途 |
|---|---|
| `~/robotarm_bags/g10-prescan-20261215-1759/` | R1948 地图、几何、观测参数和元数据 |
| `~/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012/4a25856c93/frame.cdr` | A 箱检测帧 |
| `~/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012/0dc66dcceb/frame.cdr` | B 箱检测帧 |
| `~/RoboticArm-master/docs/status/evidence/g10-planes-g6/v3/` | 配对列测量、参考掩码、场景和 P3 窗口 |
| [attachment_geometry.yaml](../../src/luggage_planning/config/attachment_geometry.yaml) | 工具水平净空参数 |

原始 MCAP 不参与这次几何复算。要回放传感器消息，请用[部署工作区的录包回放流程](../../deployment_ws/README.md)。

## 换机回灌

测试分支只带代码和[固定的输入摘要](r1948.sha256)。现场归档保存在本地。可直接复用完整回灌的目录，也可在归档机上单独生成数据包。打包无需 ROS 或构建。

```bash
./scripts/g10_planes/replay_r1948.sh --prepare-only
```

把打印目录中的 `input/` 和 `reference/` 一起复制到测试机的 `$HOME/robotarm_bags/g7-r1948/`，保留子目录结构。完成构建后运行以下命令。

```bash
./scripts/g10_planes/replay_r1948.sh --bundle "$HOME/robotarm_bags/g7-r1948"
```

脚本按清单复制并校验文件。[隔离进程](f06a/worker.sh)只读取计算输入。进程退出后，[评分器](f06a/score.py)用独立参考复核每个窗口。缺文件或摘要不符时，检查 `run.log` 中的文件名，恢复对应的原始文件。只有打包或完整回灌成功时 `exit` 才为 0。单独打包不产生报告。

## 核对报告

在浏览器打开 `p3.html`。切换 A、B 箱、朝向及修订方案，白框表示筛选后排名第一的箱底范围。用 `candidate/comparison.csv` 核对各方向和去重计数。相反朝向共用箱底窗口。

| 地图或方案 | A 箱去重窗口 | B 箱去重窗口 |
|---|---:|---:|
| P3 原图 | 6 | 42 |
| paired26 配对列修订 | 6 | 42 |
| stress47 压力测试 | 159 | 389 |
| P1 原图对照 | 868 | 1,234 |

上表是 R1948 的几何基线。查看 `candidate/*-rank.json` 的排序，按窗口 ID 关联 `candidate/*-windows.csv.gz` 中的 `production_accepted` 和 `production_reason`。原图 P3 的 48 个窗口均因箱底存在未知列而被拒绝，首个原因是 `unknown_above_floor`。两种修订都不写回预扫描。这里的候选数量不能证明实机承载能力或轨迹可执行。

可用 Node.js 和以下命令检查报告的 12 种筛选组合、只读数据包再复制、损坏帧和缺少参考文件的拒绝行为。将 `RUN` 设为完整回灌打印的目录。检查在同级新目录内修改副本。

```bash
./scripts/g10_planes/test_replay_r1948.sh "$RUN"
```

## 历史 G10 分阶段验证

以下流程用于原开发提交的验收，需要对应的父提交和计划归档。当前测试分支的 R1948 回灌使用上面的独立入口。

Build the Humble workspace first. Supply the G6 plan directory with its frozen
checksums as G6_PLAN. Paths in INPUTS.sha256 are relative to HOME unless
overridden with --inputs. Use an empty output directory on each run.

```bash
bash scripts/g10_planes/verify.sh --id F00 --parent "$(git rev-parse HEAD^)" --out "$(mktemp -d)"
```

Run at the corresponding clean stage commit. F00 checks archives before replay,
reads raw MCAP and the prescan separately, restores native voxels, reruns both
placement queries and compares every distinct window, then checks G5 and Web
fixtures. Inspect manifest.json, events.jsonl and individual stage logs.
Functional results alone do not certify hardware, latency or trajectory feasibility.

F01 adds `--id F01` on the geometry commit. It checks the installed module,
200 fixed synthetic cases, 180 orientations and exact agreement with the
frozen prescan and raw MCAP replay, including residuals and contours.

F02 uses `--id F02` on the mapping commit. It launches only a temporary
localhost observer in ROS domain 184 with a random isolated namespace.
A synthetic ray beyond the hull exercises the post-restore validity
transition. It must change no keys. This increments the observation counter.
Two read failures and a complete fresh capture check page identity and lease
release. The fixture saves layer.npz, planes.json and the request trace.
