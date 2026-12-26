# Held support replay

This isolated S2 evaluator has no execution or volume authority. The field
verdict stays `missing` until there is independent load, material and
observation qualification. Leave `SupportSnapshot.controlled` false for field
inputs. No live placement path calls these functions.

## Contract

Call `luggage_packing.held_support.evaluate_support` with the frozen snapshot,
load, centre XY, oriented footprint, requested bottom Z and all joint error
scenarios. The four orthogonal orientations each supply their own footprint
and projected centre-of-mass bounds. Coordinates are container-absolute metres
and the controlled S0 cuboid floor is 0. A rectangle is (xmin, ymin, xmax, ymax).
Cells partition the footprint without overlaps. A hole requires independent
clearance evidence. An unknown, contradictory or omitted region prevents proof.
An obstacle is rigid and contributes no bearing. The S3 caller still checks
every occupied and unknown volume independently.

Each scenario combines an XY translation, a common height shift and asymmetric
vertical error bounds. For each cell with shifted bounds L and U, constrain H
from below by U + down − compression. Guaranteed contact also requires
H ≤ L + closure − up. An unspecified H searches the global lower endpoint
and all higher contact endpoints. A fixed H stays fixed. An uncertain extra
reaction, uncovered footprint or unqualified lower body cannot pass. The
reported contact interval preserves the selected patch set. Rectangles are
clipped before integrating. The denominator is the complete bottom area.

## Controlled mechanical domain

The fixture uses horizontal, self-levelling pads with simultaneous ±1 mm
take-up followed by linear spring response. Compression and closure describe
take-up only. Settlement has a separate limit. Arms of the load-bearing panel
are checked along both principal axes by the longest uninterrupted unsupported
run, including overhang. For two bodies only full rectangular bearing strips
with a straight common seam are qualified. The bending bound uses total
weight times seam width. Each lower body's certified centre-of-pressure
rectangle already accounts for its dead weight and the specified shear demand.
This idealised material and model do not establish behaviour of real luggage.

On each patch the pressure is stiffness times an affine displacement.
Integrating force and the two first moments gives a 3 × 3 linear equilibrium
system for displacement and both slopes. Solve at all weight and centre-of-mass
vertices. Corner pressures must stay positive, and all pressure, settlement,
residual capacity, friction, tipping and minimum reaction limits apply per body.
Transfer measures the departure from half the weight. Differential settlement
uses the largest simultaneous corner-to-corner difference. For the symmetric
centred positive references reflection gives equal side reactions and uniform
pressure independently of the implementation. A separate test integrates an
eccentric load analytically. The rating values in `fixtures.py` define synthetic
parts over 10–230 N, with S0's fixed mass formula and 9.81 m/s² gravity.

## Reproduction

Use a clean S2 worktree on the frozen Orin with the D2-based workspace and
the primary evidence directory set to `D2_WS` and `E`, respectively. Set
`INPUT` to the frozen S0 v2 inputs.json. Use fresh output names for each run.

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1
source "$D2_WS/scripts/setup/env.sh"
nice -n 15 colcon build --base-paths src/luggage_packing --packages-select luggage_packing --allow-overriding luggage_packing --executor sequential --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/local_setup.bash
export PYTHONPATH="$PWD/scripts:$PYTHONPATH"
nice -n 15 /usr/bin/python3 -B -m pytest -q scripts/g10_planes/elevation/support/test_support.py
timeout 120s nice -n 15 /usr/bin/python3 -B -m g10_planes.elevation.support.verify rehearse "$INPUT" "$E/rehearse"
nice -n 15 /usr/bin/python3 -B -m g10_planes.elevation.support.verify score "$INPUT" "$E/score"
```

The first control pass warms each request once. Five further rounds alternate
case order. Each request must match its reference and take at most 250 ms on
the external monotonic clock. Neither baseline contains this boundary. Timing
covers the ready request through support decision only. Inputs, both static
views, reference, each response, metadata and timing are stored separately.
No ROS services, controllers, simulators or field sources are needed.
