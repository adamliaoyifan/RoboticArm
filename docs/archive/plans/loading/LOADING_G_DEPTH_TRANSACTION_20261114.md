# G full-depth transaction ownership — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-DEPTH-TRANSACTION; owner eng/codex/gpt-6.
Base/plan revision 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0; depends S3-O-REGRESSION.

## Scope

Make existing measured full-depth ray integration available through the sole
OccupancyMapStore transaction. Preserve CargoVolumeMapper depth ray clipping,
terminal band, hit/miss fusion and native resolution. Do not enable a ROS input,
change perception, initialize empty space or claim G simulation closure here.
Later shared physical sensor adapters supply acquisition-stamped TF, stationary
admission and self-mask receipts. This component requires container-mapped points,
finite origin, RGB-D/LiDAR modality, source frame and exact acquisition identity.
New kind has no semantic floor+5cm crop; legacy semantic INTEGRATE_VIEW unchanged.

## Behaviour and acceptance

One source-only offline unittest campaign, no simulator or scored physical run.
At native .01/.02/.05m on a .2m cuboid, five distinct measured interior-hit rays
must yield occupied terminal, free observed prefix (where a whole prefix exists)
and unknown behind. Measured wall rays must leave their terminal band unknown.
Compare complete state buffers to direct existing kernel at each resolution;
zero differences, zero fusion/geometry changes. Translated/rotated acquisition
case must match equivalent canonical grid. Snapshot/query source has measured
stamp, correct epoch and native spacing. Prior frozen snapshot stays unchanged.
Same operation retry is ALREADY_PROCESSED with zero writes; changed content under
same operation conflicts; same source/stamp under new operation refuses; equal
timestamps from different sensors remain distinct. Reset invalidates old epoch.
Invalid modality/frame/origin/shape/stamp, unsettled, stale identity and empty or
all-rejected returns must not mutate voxel arrays, query identity, lifecycle or
consume successful operation identity. Include free-only wall observation.
No cross-view source mixing. Existing store/confirmation/lifecycle/depth suites
must pass. All named finite cases are AND; minimum one observed case per listed
condition and three resolutions, otherwise not_evaluated. This verifies exact
behaviour, not production per-frame reliability or a speedup.

Command (from workspace):
`PYTHONPATH=src/luggage_perception:src/luggage_description:src/luggage_planning:src/luggage_mapping python3 -m unittest discover -s src/luggage_perception/test -p test_grid_depth_transaction.py -v`
Also run existing test_occupancy_map_store.py, test_occupancy_map_store_confirmation.py,
test_occupancy_map_lifecycle.py and pytest test_depth_view_rays.py. Record exact
commands, counts and exit codes. Required zero failures/errors/skips. Build/install
and ROS/simulation are subsequent integration gates, not claimed here.

## Evidence/revision

Capture revision, owned diff and foreign-dirty baseline before edits under
`docs/status/evidence/loading_tolerance_go/20261114/g_depth_transaction/`.
Preserve failed unittest logs and exact inputs; bounded analytical inputs stored
in fixture source. Each attempt has new log name, no overwrite, total cap256MiB.
No scored artifact certification while editing. Commit only owned source, closest
architecture contract and focused tests after passing. Role/thread completion
names real commit; whole goal, G ingress/init and G full model remain open.
