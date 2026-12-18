# Elfin S20 luggage loading cell

## G7 测试分支

本分支基于 `g7-preflight` 的 `6eb1597d`，已集成 PR1 四姿态手选、离线高程初版和纯 LiDAR 诊断。测试入口使用 G10 只读选面流程。R1948 回灌可独立运行，生成 P3 对照图和逐窗结果。两条路径均不签发运动计划。

[P3 感知与实机闭环进展](scripts/g10_planes/P3_PROGRESS.md) · [708 帧雷达复核](scripts/g10_planes/lidar/README.md) · [U1 夹具采集](scripts/g10_planes/lidar/fixture/README.md)

[构建和回灌指南](scripts/g10_planes/README.md) · [现场只读复核](scripts/g10_planes/f06g/README.md) · [Web Lite 操作](deployment_ws/scripts/orin_web_lite/README.md)

在已构建且有原始归档的 Orin 上，从仓库根目录运行以下命令。其他机器先按指南取得离线数据包。

```bash
./scripts/g10_planes/replay_r1948.sh
```

打开输出目录里的 `p3.html` 查看候选，用 `candidate/comparison.csv` 核对计数。原图 P3 的 A、B 箱分别有 6、42 个直立几何候选，均未通过生产准入。

![G7 离线回灌与现场只读复核架构](docs/diagrams/g7-r1948.svg)

## Workspace

ROS 2 Humble workspace for measured luggage perception, ULD occupancy,
placement planning and certified pick/carry/place execution.
The default joint-operation profile feeds occupancy from LiDAR. RGB-D remains
the pickup sensor. `rgbd` and `rgbd_lidar` stay explicit overrides.
Certified placement selection keeps the floor/support and adjacent-depth window,
prefers less release-envelope overlap with fixed-hull boundary voxels, then ranks
opening-connected remaining space and measured adjacency. Remaining-space
differences within one grid-cell perimeter band permit adjacency to decide.
The trace retains every certified score and its selection reason. This changes ranking
only; map evidence, safety margins and full-motion certification remain authoritative.

See the [2026-12-15 OCC and mixed-load report](plans/2026-12-15-occ-closure.md)
for five scored Gazebo runs, the separate ten-box repeat and remaining
execution and planning failures. The [preloaded ULD trials](plans/2026-12-14-adaptive-vertical-results.md)
used a different starting layout.

Repository layout: [source packages](src/README.md), [tools](scripts/README.md),
[generated outputs and dependencies](docs/architecture/workspace_layout.md).
Motion planning source is in `src/luggage_planning`; `install-*` directories are
build outputs, not modules. `scripts/setup/install_dependencies.sh` installs what
`colcon build` cannot fetch itself on a fresh host (ROS apt layer, rosdep keys,
pip-only libraries, the frozen semantic prefix, offline checkpoints); `--dry-run`
lists the steps. `source scripts/setup/env.sh` is the shell entry for tools and
tests: it puts ROS's own `/usr/bin/python3` (3.10 on Humble) first and sources
ROS plus the overlay, so run everything with conda environments deactivated.

Start with [the project guide](docs/README.md) for current entry points,
configuration, module ownership and validation boundaries. The guide separates
packing, independent pickup/planning, simulation and real-cell deployment.

Architecture contracts live in [docs/architecture](docs/architecture/README.md).
Agent workflow is defined in [AGENTS.md](AGENTS.md).

Optional [container observation and spatial priors](docs/architecture/observation_priors.md)
keep targeted pre-pick observation, partial entry surveys and immutable deployed
structure in separate owners. They require explicit configuration and real
deployment evidence; implementation controls do not establish live capacity.

## Perception and recording

The D555 supplies RGB-D for pickup. The Mid-360 updates the default occupancy
map independently. A pickup request can gate YOLO while sensor acquisition
and mapping continue. The [data flow](docs/architecture/sensor_data_pipeline.md)
shows where pairing, segmentation and map integration happen.

| Need | Where to start |
|---|---|
| Run the current cell | [Deployment guide](deployment_ws/README.md) and [project guide](docs/README.md) |
| Recover the frame and contact poses used for a pick | [Local Pick record](docs/architecture/pickup_recording.md#local-pick-record) |
| Choose a recording format or check what has passed | [Profiles, tests and open work](docs/status/perception_recording_20261212.md) |

Pickup defaults to continuous operation. For on-demand YOLO and exact local
records on Orin, use `pickup_mode:=event pickup_in_process:=true`. Start
`deployment_ws/scripts/record.sh` to record sensor streams independently.
The recorder's Event option saves an emergency-stop window.

Integration `58256892` passed the three-box Gazebo run and replay with
measurement history in an explicit 5 ms world. Two runs at the default
10 ms step stopped during post-placement checks. See the
[results and limitations](docs/status/perception_recording_20261212.md).
