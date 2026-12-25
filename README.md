# Elfin S20 luggage loading cell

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

Use the [MuJoCo runner](scripts/production/SIMULATION.md) for simulation.
The default launch checks readiness. Motion requires `--start`.
Historical recordings can be [reviewed offline](docs/runbooks/sim-chain-development.md).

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
| Select recording modes and topics | [Recorder menu and replay](deployment_ws/README.md#录制和回灌) |
| Check integration progress and field tests | [Perception and recording status](docs/status/perception_recording_20261212.md#计划进度) |

Pickup defaults to continuous operation. For on-demand YOLO and exact local
records on Orin, use `pickup_mode:=event pickup_in_process:=true`. Start
`deployment_ws/scripts/record.sh` to record sensor streams independently.
The recorder's Event option saves an emergency-stop window.

Local `master` includes the perception and recorder integration as of
`d762121a`. The tested runtime `58256892` placed all three boxes in an
explicit 5 ms Gazebo world. Replaying the full detections required measurement
history. Two runs at the default 10 ms step stopped during post-placement
checks. [Orin and planning-host tests](docs/status/perception_recording_20261212.md#后续验收)
are pending. Performance tuning and code reduction follow those tests.
