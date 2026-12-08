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
