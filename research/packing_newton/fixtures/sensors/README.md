# Replay wrist observations on the synthetic N4 worlds

Use an installed Humble workspace and a verified N4 `reference/input.json`.
Choose a fresh output directory. This command runs the installed observation
store on CPU without launching a simulator, robot or ROS graph.

```bash
source scripts/setup/env.sh
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_sensor_reference.py \
    --manifest "$N4/reference/input.json" --out "$OUT"
```

`joints.json` contains synthetic six-joint samples in S20 order. Inverse
kinematics placed the Livox origin at the three N4 viewpoints and pointed
the depth camera down over the pickup platform. These samples test the
sensor transforms. They carry no path or collision certification.
The adapter expands the production S20 URDF with the frozen scene and uses
the matching joint sample for each acquisition. Its FK interface also accepts
the P12 model.

The synthetic Livox scan aims at the N4 floor grid. It records sensor-relative
returns at micrometre resolution, then passes them to the installed observer
in container axes. Missing returns provide no free-space evidence. Each
world keeps its exposure transforms, ray payloads, two sets of observer
receipts and a comparison for each view. A passing run matches all voxel
states, evidence sources and surface states. The maximum surface height
error is 0.1 mm. The F3 next-box check must accept the open route and reject
the blocked route with `edge_occupied_overlap`.

F1 and F2 also replay a five-frame, aligned 640 by 360 pinhole RGB-D
observation at the pickup station. The bench has a horizontal box and
platform. A depth step supplies the instance proposal. This fixture measures
the production depth component, dynamic top, support filter and suction
ranking. Recognition in clutter, camera noise and physical calibration
remain unevaluated. The detector receives pixels and transforms. Its
measured footprint can be smaller than the rendered box after mask erosion.
The original and reloaded observations must match in identity, support
history, domain digest and ranked grasp IDs.
