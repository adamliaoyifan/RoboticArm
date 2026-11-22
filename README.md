# Elfin S20 luggage loading cell

ROS 2 Humble workspace for measured luggage perception, ULD occupancy,
placement planning and certified pick/carry/place execution.

Start with [the project guide](docs/README.md) for current entry points,
configuration, module ownership and validation boundaries. The guide separates
packing, independent pickup/planning, simulation and real-cell deployment.

Architecture contracts live in [docs/architecture](docs/architecture/README.md).
Agent workflow is defined in [AGENTS.md](AGENTS.md).

Optional [container observation and spatial priors](docs/architecture/observation_priors.md)
keep targeted pre-pick observation, partial entry surveys and immutable deployed
structure in separate owners. They require explicit configuration and real
deployment evidence; implementation controls do not establish live capacity.
