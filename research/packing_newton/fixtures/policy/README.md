# Inspect a recorded position decision

Use the installed Humble workspace. Run these commands from its root.
Set `RUN` to one closed request directory with `events.jsonl` and `health.json`.
Choose a new `OUT` outside the recording. Keep the original files in place.
System NumPy matches the numerical environment of the recorded support fits.

```bash
source scripts/setup/env.sh
export PYTHONNOUSERSITE=1
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py import --run "$RUN" --out "$OUT/case"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py inspect --case "$OUT/case"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py rank --case "$OUT/case" --out "$OUT/native"
```

Import writes a file index, a checksum and stage results. Inspect verifies
the index and source checksums. Rank replays the native position comparator
over each complete window. Check that the original native order matches the
replayed order. A different policy can change that order without changing
the recorded dispatch. No command starts planning, simulation or execution.

For the PE-v1 matrix, also import and inspect the following original directories.

| Input | Expected result |
| --- | --- |
| D, one request from the P02 fixture | Recovered native position order and original dispatched IDs for each window |
| X, the Gazebo event run with the first certificate and side-view completion | Admission passes. Execution stopped at 178 of 475 columns. The driver reports INCOMPLETE |
| physics5, the archive containing `live/event/pickup_records` | Three measurements reconstructed from the recorded support history and observed domains |
| F3-open and F3-blocked, one N4 comparison directory each | The original candidate passes in the first and fails with `edge_occupied_overlap` in the second |
| R5 and R6, one C1 export each | Map diagnostics only, with the original missing fields |

The historical inputs lack complete waiting windows. Rank must exit nonzero
for each. An available original action means the reader found the recorded
receipt. It gives no authority to run that action.
