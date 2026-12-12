# Verify synthetic Newton releases

N3 uses the [C2 offline export](../fixtures/README.md) and a CUDA device.
The checks cover free motion in the frozen deployment hull and the effect
on old boxes. Field accuracy, tool slip, load capacity, arm motion, observed
occupancy, and policy performance remain unevaluated.
The [throughput procedure](THROUGHPUT.md) measures fixed-duration releases separately.

## Run the installed wheel

Use a shell without ROS or Conda. Set `C2_LIVE` to the absolute path of
C2's successful `live` directory. Set `E` to a fresh directory under the
primary workspace's `docs/status/evidence/newton_policy/N3/<commit>/`.
Start at the repository root.

```bash
unset PYTHONPATH PYTHONHOME
export PACKING_N3_INPUT="$C2_LIVE/input.json"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
R="$PWD/research/packing_newton"
D="$(mktemp -d)"
V="$D/env"
uv venv --python 3.12 "$V"
uv pip sync --python "$V/bin/python" "$R/requirements.lock"
cp -R "$R/runtime" "$R/policy" "$R/physics" "$R/sensors" "$R/episodes" "$R/evaluation" \
  "$R/arm" "$R/devices" "$R/cell" "$R/pyproject.toml" "$D/"
uv pip install --python "$V/bin/python" --no-build-isolation --no-deps "$D"
uv pip check --python "$V/bin/python"
cd "$D"
mkdir -p "$E"
"$V/bin/python" -I -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    --basetemp="$E/tmp" physics/tests runtime/tests
"$V/bin/packing-newton" verify N3 --manifest "$PACKING_N3_INPUT" --out "$E/live"
```

The command refuses an existing output directory. It verifies the frozen
input SHA-256, the sibling C2 result, the hashes of all four reconstructions,
their source identities, and the fitted poses and dimensions. F0 through F3
use the fits. F4 and F5 use the control bodies in the manifest.

## Interpret the result

Read `live/result.json`. A successful run exits 0 with `passed=true` and
35 case records. Each of the seven actions runs alone, in a mixed batch,
with only F0 translated 15 mm in X, restored in the same model, and in a
reversed batch. Every body must reproduce its settled centre within 1 mm
and orientation within 0.1°. Each world must produce the same set of contact
pairs. The perturbation check removes the deliberate F0 displacement and
compares every frame of every body.

| Fixture | Required outcome |
|---|---|
| F0 and F1 | Stable floor placement |
| F2 | Stable bridge with both fitted supporters |
| F3 | Two stable first placements. The next carryon fits after one and overlaps cargo after the other. The check uses the settled oriented boxes. |
| F4 | At least 50 mm of fall and a missed target |
| F5 | Contact with the old box, more than 10 mm of final movement, and a neighbour failure |

The table describes expected outcomes. The two negative controls must have
`outcome.success=false` to pass. Synthetic success requires all bodies to
stay below or at 0.02 m/s and 0.05 rad/s throughout the final 0.5 s.
The release target allows 20 mm of centre error and 5° of tilt. Any old
body moving over 10 mm or turning over 3° at any step fails separately.

The solver uses 24 XPBD iterations at 240 Hz for all 1,200 free steps.
All seven inward hull planes have a 0.5 mm contact margin to account for
finite solver convergence. The signed corner test uses the original hull
at every frame with 1 µm for float32 rounding. The margin can move boxes
initially flush with the floor. F5 displacement depends on solver settings
and does not estimate physical friction.

The research support check requires a final solver pair and matching
horizontal faces within the margin plus rounding allowance. It clips the
two possible supporting rectangles against the new footprint and subtracts
shared contact area. At least 60% must contact. This also places the projected
centre inside the convex hull of the contact patches.

## Inspect or replay a run

* `live/restore/` holds the consumed C2 files. Pass its `input.json` as
  `--manifest` and a fresh directory as `--out` to repeat the check.
* `live/colliders.npz` holds the mixed model's body, inertia, shape,
  material, gravity, and world arrays. The verifier checks the seven
  plane equations against the C2 descriptor after Newton builds the model.
* Each case links a compressed NPZ by SHA-256. Positions use absolute
  `container_link` metres. Rotations use XYZW. The tool follows the C2
  path by linear interpolation at 240 Hz. Ideal attachment sets the box
  centre to tool position minus the rotated offset. `tool_container` and
  `attached` end at the release time. Old boxes remain at the C2 poses
  until then. The tool has no collision or suction model.
* At release, Newton receives the last attached pose and final segment
  velocity once. `poses[0]` and `speeds[0]` are this initial state.
  Samples 1 through 1,200 are Newton outputs, with old bodies first.
  Speeds contain linear XYZ followed by angular XYZ.
* `contacts[k,i,j]` marks a narrow-phase pair with `i < j` at the start
  of free step `k`. Use the case's `shapes` array to decode the indices.
  Newton uses a 5 mm detection gap per shape. A pair records proximity
  and does not establish positive force.
