# C2 offline fixtures and reconstruction

[OFFLINE.md](../OFFLINE.md) defines this check. It uses labelled, noiseless
cuboid faces. No robot, ROS graph, Newton installation or GPU is required.
Physical acceptance remains unassessed until F1–F3 have field scans,
independent rescans and measurements.

## Run from the workspace root

Set `C1_LIVE` to the directory containing the exported `R5/case` and
`R6/case`. Choose a fresh evidence directory for `E`.

```bash
source scripts/setup/env.sh
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    scripts/production/test_packing_c2.py
/usr/bin/python3 scripts/production/packing_case_export.py verify C2 \
    --manifest research/packing_newton/fixtures/manifest.json \
    --data-root "$C1_LIVE" --out "$E/live"
```

The command verifies the frozen SHA-256, scene descriptor, WORLD transform
and catalog sizes and nominal masses. The [manifest](manifest.json) pins the
separate [synthetic caliper readings](gauges.json). New fixture versions
require reviewing both files and updating the checksum in `manifest.sha256`.
The checksum is over the file bytes including the final newline.

## Scene identity

The scene path in the C2 manifest records the original deployment path.
[scene_tf_c2.yaml](scene_tf_c2.yaml) preserves those exact bytes for offline
checks and G1 v1 replay. A v1 selector requires that scene in the profile.

G1 v2 selectors pin the current deployment and the original C2 manifest.
[g1_scene.json](g1_scene.json) binds their hashes to the current WORLD
transform. The hull and box poses in `container_link` stay fixed. Keep the
selector, manifest, and G1 binding beside the staged SDF for launch checks.
Only the requested first task layer goes to planning.

## Neutral physics input

A consumer can read `manifest.json` with a JSON decoder alone. Positions are
absolute in `container_link` in metres, dimensions are XYZ lengths, and
quaternions are XYZW. Each body refers to a row in `bodies`. Inertia is a
row-major tensor in kg m² about the body centre of mass. Friction, box
contact, uniform density, scripted orientations and ideal attachment are
synthetic assumptions. Catalog dimensions and masses are for fixture
generation only. Keep this file, gauges and fitted bodies off policy inputs.

For each action, restore the same `old_boxes`. Interpolate the tool positions
linearly in seconds and hold the action quaternion fixed. The attached
centre is the tool position minus the rotated `tool_offset_body`. Release
at the last sample with the last segment velocity. The target is the
desired settled centre. The script ends 10 mm above that target.

| Layout | Initial arrangement and check |
|---|---|
| F0 | Empty reference with a floor target. |
| F1 | Quarter-turned carryons at X ±0.48 leave a 0.56 m channel. |
| F2 | Two carryons meet at Y −0.20. Both support the bridge 0.25 m above the floor. |
| F3 | The high and low boxes leave a 35 mm gap. The short box has only a top patch. The first action at Y 0.18 leaves the next carryon target clear. Y −0.50 blocks it. |
| F4 | An unsupported target lies 0.20 m above the floor. N3 checks the drop and target failure. |
| F5 | The new box approaches at 1.2 m/s along +X, offset 0.12 m laterally, with 5 mm horizontal separation at release. N3 checks neighbour motion. |

The independent target check uses the deployment hull and
`HorizontalContactSupport` on a 5 mm scoring grid aligned to all base edges.
Each positive fixture has full geometric contact. These checks establish
neither load capacity nor robot reachability. Physical outcomes stay
`not_evaluated` in C2.

## Evidence and limitations

* F0–F3 write `survey.npz` with WORLD points grouped by box and labelled
  face. Each patch includes its complete outer edges. Array axes run along
  body +X and +Y on the top or +Y and +Z on the negative X face. The labels
  resolve orientation symmetry. This exercise does not test segmentation,
  visibility prediction or noisy sensor calibration.
* The fitter reads the scan, transform and per-case `gauges.json`. The top
  spans give footprint and orientation. A visible side gives height. An
  independent gauge can supply missing height. Without either, a top alone
  remains `underdetermined`. Hidden faces and unobserved space stay unknown.
  The output `reconstruction.json` records measured patches, gauge constraints,
  residuals, input error bounds and fitted geometry separately.
* Each `result.json` links the reference and recovered pose errors. F1–F3
  report a cold run, one warmup and five timed reads, fits, writes and
  validated readbacks. The median limit is 30 s. A range over 30% of the
  median makes timing unevaluable. The command returns a nonzero status
  for missing inputs, failed checks or unevaluable offline timing.
* R5 and R6 only produce `diagnostics.json` plus the check result. Active
  voxel counts use each C1 archive's own floor, ceiling, mask and Z layers.
  The unmodified C1 data retains the exact unknown regions. The verifier
  infers no old boxes, load ratings or placement permissions from these maps.
