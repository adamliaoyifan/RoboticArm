# Controlled measured contact

`evaluate_measured(snapshot, evidence, *, center_xy_container, footprint,
bottom_z_container, size_wdh, bodies, load, scenarios)` adapts the S1 optical
fixture to S2. All coordinates are container-absolute metres. This accepts a
fixed commanded bottom and one of the four S0 oriented dimensions. Supply the
independently established support bodies and load. The caller must retain the
original volume and perform the S3 release, hull and swept-volume checks.

The adapter binds the surface and volume to one observer source and checks
the static two-station calibration with 0.5 mm quantization uncertainty. It
requires a current, qualified single layer with native sensor occupancy for
each bearing patch. The space under a bearing patch may be unseen. A gap
contributes zero contact and needs an active free volume from one 20 mm cell
below the lowest commanded bottom through the highest possible box top.
Only sensor evidence and the S0 declared-empty fixture prior qualify that
space. No state, source, layer or map is rewritten. No field data qualify.

## Reproduce

Use a clean checkout and the Release S0 underlay with identical observer
sources. Set `D2_WS` to its worktree and `E` to a fresh evidence directory.
The native observer is a ROS-free executable and writes the full three-frame
requests, receipts, columns and volumes for each of three independent scenes.

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
source "$D2_WS/scripts/setup/env.sh"
export PYTHONPATH="$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PWD/src/luggage_mapping:$PWD/src/luggage_planning:$PYTHONPATH"
export S1_OBSERVER="$E/observe_windows"
nice -n 15 /usr/bin/python3 -B -c 'import sys; from g10_planes.elevation.held_fixture import build_observer; build_observer(sys.argv[1])' "$S1_OBSERVER"
CONTACT_OUT="$E/rehearse" timeout 120s nice -n 15 /usr/bin/python3 -B -m pytest -q --tb=short scripts/g10_planes/elevation/support/test_measured.py
CONTACT_OUT="$E/score" CONTACT_SCORE=1 nice -n 15 /usr/bin/python3 -B -m pytest -q --tb=short scripts/g10_planes/elevation/support/test_measured.py
```

Every control is evaluated once as warmup, then five times with alternating
case order. All must match `truth.json` and stay within 250 ms measured from
ready S1 evidence and pose through returned decision. The source controls
exercise a full standard plate, a 420 mm strip, and two tagged carryon plates.
Shifting the standard target by 22.5 mm clips 7.5 mm of its 450 mm depth
on the strip, changing support from 60% to 59%. The twin fixture has an
80 mm opening along the 550 mm footprint axis. Reflection symmetry gives
half the frozen carryon load per plate. The intervention name identifies
the exact change in `_mutation`. The trace records each response against
its unchanged upstream fixture, command and timing. No timing comparison
is available for this new adapter.

## Fixed entry contact

Use `entry_contact.evaluate_entry_contact(snapshot, index, ...)` with the E2
index from `propose_layers(snapshot, heights)`. Supply the oriented footprint,
fixed centre and bottom in container metres, the original WDH, and the
support bodies, load and joint error scenarios. Each shifted footprint
selects E2 layers by their original S1 indices. S2 clips the measured cells
to the entire footprint and tests every scenario at that same bottom.
Fitted planes and nomination bands contribute no extra area.

The report includes the source digest, layer IDs, height intervals, areas in
square metres, and the index of the worst contact scenario. Each scenario
records clipped contact rectangles per instance, gaps, missing regions,
interference and available reaction bounds. `MeasuredAdmission` puts this
report in `support`. Its fixture gate remains unchanged.

For offline field replay, pass an independent `FieldEvidence` reference
with the frozen observer snapshot, canonical S1 calibration bytes, qualified
S1 observations, box dimensions and load records. The adapter compares the
station geometry, exposure times, instances, mechanical limits and scenarios.
Current S1 qualifies only the fixture. R1948 has no independent field
qualification. Its report lists the missing inputs and sets `field_status`
to `not_evaluated`. No report grants a motion permit.
