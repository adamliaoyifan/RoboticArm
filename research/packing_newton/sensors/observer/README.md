# Offline N4 observer capture

The [synthetic sensor contract](../CONTRACT.md) fixes the three viewpoints,
acquisition times and branching workload. This Humble adapter runs a fresh
installed `uld_occ_observer::ObservationStore` per world and uses the
installed `luggage_mapping.observer.assemble_snapshot` for each view.
It starts no ROS graph, simulator or GPU worker. It accepts no cargo poses,
catalog dimensions or placement commands.

## Call from the Humble driver

Run from the workspace root with `scripts/setup/env.sh` sourced. Keep
`build_dir` and each `world_dir` unique. The build context can be shared
across Python worker processes.

```python
from research.packing_newton.sensors.observer.capture import prepare, capture

context = prepare(scene, build_dir)
for snapshot in capture(context, frames, world_dir):
    consume(snapshot)
```

The caller supplies C2's scene SHA-256 and geometry descriptor, and resolves
the acquisition transform upstream. Sensor axes align with `container_link`.
Each frame carries a positive integer `stamp_ns`, an absolute
`origin_container` in metres, sensor-relative `points_um` of shape
`[N, 3]` and dtype `int32`, and one `uint8` `structure_terminal` flag per
return. A flag of 1 suppresses the occupied endpoint of a structural ray.
The owner determines which cells become free. Unknown cells stay unknown
until O has evidence. O returns volume arrays in ZYX order and absolute
surface heights in the frozen container frame.

The adapter checks all three owner receipts before yielding the first
snapshot. Each view needs a later acquisition, an integrated observation,
at least one free or hit key, and an exact match between receipt and
snapshot identity. O advances the observation revision for each integration
and advances the map revision when cell values change. An error aborts
the world. Consume the iterator to completion before declaring success.

## Measure native capture

For the CPU benchmark, `capture_native(context, frames, world_dir)`
performs the same three integrations and validates all receipts. It
returns the three native snapshot identities in acquisition order and
leaves each view's native pages on disk. `voxels.bin` stores one byte
per cell in ZYX order for each of two consecutive arrays, state then
evidence source. `columns.tsv` stores X index, Y index, active count,
known count, occupied flag and absolute top Z in metres. Compare both
files before removing duplicate pages. This timing ends before Python
assembles ROS surface messages for the C1 archive.

## Inspect evidence

`build.json` records the compiler command, installation prefix, input and
output hashes, and effective profile. The build directory contains the
executable, frozen geometry and a copy of the installed 0.01 m profile.
Each world's `result.json` records progress, subprocess status and timing.
View directories `0`, `1`, `2` retain these artifacts.

- `frame.json` binds stamp, origin, counts and SHA-256 to `rays.bin`.
  The first 12N bytes are XYZ triplets of little-endian int32 micrometres.
  The remaining N bytes are the terminal flags in matching order.
- `receipt.yaml` records native counts, revisions, timings and O identity.
- For assembled snapshots, `trace.json` binds the native source, content and provenance hashes to
  the input frame, build and receipt. C1 owns snapshot persistence.
  Unassembled `voxels.bin` and `columns.tsv` stay available on failure.

For reset comparisons, check native states, evidence, source, surface
records and decoded ROS message fields. CDR alignment bytes can differ
between serializations of identical typed data.

## Focused offline tests

```bash
source scripts/setup/env.sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q \
    scripts/production/test_packing_n4_observer.py
```

These tests use a small synthetic hull, installed static O libraries and
two rays per view. They check incremental observations, occlusion, reset,
identity and refusal before planning. Field sensor accuracy and policy
admission are outside this check.
