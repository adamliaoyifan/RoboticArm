# N4 synthetic LiDAR

Follow the [N4 contract](CONTRACT.md) for the Humble export and O comparison.
Only the sensor step runs in the independent Python 3.12 environment. It
uses NumPy on CPU. All five controls are synthetic and have no held-out
site accuracy measurement.

## Run from the installed package

Use the isolated [N1 installation](../runtime/README.md) including the
`sensors` directory when staging the package. Keep `V` and `D` from that
procedure. Set `PACKING_N4_INPUT` to the absolute path of the passing N3
`live/result.json`. Set `E` to a fresh N4 evidence directory containing
the Humble export in `reference/`.

```bash
cd "$D"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
"$V/bin/python" -I -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    --basetemp="$E/rays-tests" src/sensors/tests/test_packing_n4_rays.py
"$V/bin/packing-newton" verify N4 --manifest "$E/reference/input.json" --out "$E/live"
```

The external command requires only `reference/input.json` and its sibling
`source/`. The source snapshot retains the passed N3 receipt, pinned C2 input,
mixed collider archive and five mixed traces. Keep these simulation inputs
outside the planner. The sensor reads each trace's poses, using old boxes
at release for the initial scan and every settled box for the next two.
The synthetic clock starts the action at 1 s. The 0.3 s tool path and 5 s
release simulation finish at 6.3 s. The last view is one second later.

## Read the result

The command exits 0 when the reversed world schedule and the original
schedule reloaded from disk both match the reference. Check `live/result.json`
for `passed`, the manifest digest, both schedules and per-case SHA-256
digests. The comparison uses the quantized arrays, so ZIP compression
differences between NumPy versions do not affect ray equality. On failure
retain the reference, the partial replay, and the report with `stage`,
`reason` and `detail`. Replay into a new output directory.

Each `<action>.npz` contains three frames of 69,144 beams. X varies slowest.
Each beam terminates at the nearest oriented box or hull plane. A missing
echo supplies no free-space evidence. The fixed closed-hull control must
return one endpoint per beam.

| Array | Shape | Meaning |
|---|---|---|
| `stamp_ns` | `[3]` | Synthetic acquisition and transform time in nanoseconds |
| `origin_container` | `[3,3]` | Absolute container XYZ in metres |
| `points_um` | `[3,69144,3]` | Signed int32 LiDAR XYZ in micrometres, nearest integer with ties to even |
| `structure_terminal` | `[3,69144]` | uint8, one within 2 µm of a known hull plane, zero elsewhere |

The LiDAR axes coincide with the container axes. The observer should
translate each endpoint once, at acquisition time. Use
`read_rays(manifest, replay)` to verify and load only the installed run.
Omission of `replay` selects the reference. The export, replay and comparison
must use separate directories.
