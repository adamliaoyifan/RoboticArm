# Offline packing cases

A case captures one map lease at one decision point. The reader uses Python
and NumPy. Only the Humble adapter imports production packages. No command
here starts a robot or simulator. Only the bag verifier starts ROS nodes.

## Verify the synthetic cases

From the workspace root, set `E` to a fresh run directory under
`docs/status/evidence/newton_policy/C1/<revision>/`.

```bash
source scripts/setup/env.sh
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="$PWD/src/luggage_planning/test:$PYTHONPATH"
export ROS_LOG_DIR="$E/ros_logs"
/usr/bin/python3 -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    scripts/production/test_packing_c1.py
/usr/bin/python3 scripts/production/packing_case_export.py verify C1 \
    --manifest research/packing_newton/cases/verify.json --out "$E/live"
/usr/bin/python3 scripts/production/packing_case_export.py inspect \
    --case "$E/live/T-admission/case"
```

The five synthetic cases use 2 cm cells and a 0.12 × 0.10 × 0.10 m payload.
The unit test queries the production placement selector after loading each case.

| T case | Floor | Stack |
|---|---|---|
| flat plateau | yes | yes |
| unknown below top | yes | yes |
| unknown above top | yes | no |
| free | yes | no |
| unknown | no | no |

The sixth case records a deliberate overlap on the plateau. The production
replay must reproduce both `accepted=false` and `edge_occupied_overlap`.
The CLI runs `replay_placement_admission.py` against the exported store.

## Replay a recorded unloaded hand survey

Use a dedicated unused localhost ROS domain. The reader checks for other
nodes before publishing and runs only the installed self mask and observer
with simulated time. Each bag must be an unloaded survey. The verifier
publishes recorded joints, dynamic and static TF, and native Livox clouds.
It waits for both TF and joints to cover each scan, then drains the tail.
Compare the published count with the integrated count and inspect the
receipts before interpreting the final snapshot. `frontend.log` records
the filter verdict per scan. One accepted scan can emit several slices.
`receipts.jsonl` records the observer outcome per slice. Nonzero
`missing_frontend_status` or `slices_without_receipt` indicates a gap.
An input scan is not a unit of integration.

Supply a manifest like `recordings.json`. Paths resolve under the chosen
data root. Each profile directory must have the recorded `scene_tf.yaml`,
`self_mask.yaml` and `observer.yaml`. The observer's geometry and config paths
must resolve to the archived files. The manifest pins the SHA-256 of
these files, the MCAP and its metadata. If moving an archive, explicitly
rebind the observer paths then regenerate and review the inventory with
`packing_case_bag.inventory(bag, profile)` before running. R5 and R6 use
the archived 2.01 m ceiling.

```bash
source scripts/setup/env.sh
ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 scripts/production/packing_case_export.py \
  verify C1 --manifest research/packing_newton/cases/recordings.json \
  --data-root "$DATA_ROOT" --out "$E/recordings"
```

## Interpret the report

`result.json` lists each case, its backend, digests, missing inputs,
timings, and first error. Each case also has its own report and the output
of a fresh `inspect` process. A nonzero exit means that at least one
requested check failed or lacked inputs. The exporter refuses an existing
output directory.

`passed` covers the requested cases. `live_status` requires R5, R6 and
T-admission. The synthetic manifest leaves R5 and R6 `not_evaluated`.
A `bag` entry requires an explicit `--data-root` or manifest `data_root`,
a case ID, session, tick, and the recording's input bindings. The adapter
calls `packing_case_bag.rebuild_snapshot(entry, data_root=..., out=...)`.
It requires an observer `MapSnapshot` plus JSON metadata with
`integrated_frames >= 1` and the recorded `scene`. A cached map cannot
replace a recording. The two reserved coverage IDs must match the MCAP
digests in `recordings.json`, both before and after replay. Other recordings
use distinct IDs. The neutral reader recomputes the observer planning hash
from the captured content. The Humble reader also checks the decoded surface
message against the record without comparing transport padding.

Each bag and each fixture marked `probe` runs one initial check, one warmup
and 20 serial exports. Each timed event includes writing the case, reading
it back, and comparing the full native snapshot. The 19th sorted duration
must be at most 2 s. The synthetic probe checks the timing procedure only.
Keep the baseline snapshot read and the five measured rounds separate.

| Stage | Evidence |
|---|---|
| `map_diagnostics` | Exact map, cargo records, source and scene |
| `decision_replay` | A bound production admission record with matching decision and first reason |
| `physical_reconstruction` | A separate scene file bound to this case and explicitly supplied to `inspect --physical-scene` |

A placement admission covers one predicate. Full Prepare stays
`not_evaluated`. A historical bag without a measured incoming box and
suction domain supplies neither. A physical scene's `inputs_present`
reports data availability only. Independent reconstruction checks belong to C2.

## Archive contract

`scripts/production/packing_case_export.py` exposes
`write_snapshot(path, snapshot, *, case_id, session, tick, scene, ...)` and
`read_snapshot(path)`. Optional JSON fields are `robot_state`, `measurement`,
`suction_domain`, `budget`, `configuration`, and `versions`. Omitted fields
remain absent in the evidence and appear in `missing`. Pass the original
`prepare_request_cdr` bytes and `admission=(store, replay_sha256)` when
available. The adapter checks request epoch, revision and geometry. Admission
also requires the recorded `scene.world_from_container` transform.

The `packing_case_v1` manifest binds `case_id/session/epoch/revision/tick`,
the clock domain, the complete map source, scene with the observed hull
descriptor, and volume metadata. It includes SHA-256 digests for the scene,
compressed payload and manifest body. `map.npz` holds byte arrays for
native states, active mask, evidence sources, surface record and confirmation,
surface CDR, and optional Prepare CDR. Preserve CDR as captured because
re-encoding the same message can change padding bytes. `admission/` contains
the two original content-addressed production objects when available.

```python
from research.packing_newton.cases import read_case

case = read_case(path)
states = case.arrays()['states']
source = case.metadata['source']
```

Voxel order is `[z,y,x]`. The native surface keeps its own `[x][y]` order.
The voxel origin and v2 surface heights use absolute `container_link`
coordinates in metres. Only `inner_size[2]` holds the ceiling minus the floor.
Use the archived descriptor for every case, including historical geometry.

Keep physical truth out of map and decision inputs.
`cases.physical.write_physical_scene(path, case, source=..., objects=...)`
writes a separate file. Each body includes its ID and source, absolute
`center_container`, `quaternion_xyzw_container`, `dimensions`, `mass_kg`,
`center_of_mass_body`, nine row-major `inertia_body` values, `friction`, and
`contact_geometry`. An explicit empty list records an empty fixture.
`read_physical_scene(path, case)` verifies the checksum and case binding.
A policy consumer only needs `read_case`.
