# Actual mixed-input refusal diagnosis without cargo motion

Parent LOADING-TOLERANCE-GO-20261113; subtask S5-MIXED-TF-DIAGNOSTIC generation1;
owner eng/codex/gpt-6. Base/plan4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9;
depends S5-MIXED-BOUNDARY-CAPTURE. Package build86 unchanged, qualified root capture.

## Procedure and finite outcomes

Check no foreign Gazebo/bridge processes and production runner readiness's clock
exclusivity. Run one non-scored STARTUP_READY job on ROS domain7, full S20/current
scene, native2cm observer, rgbd_lidar. No --start, no box spawn, empty declaration,
vacuum or deliberate motion; keep original default startup posture. Exact command:

scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/o_mixed_tf_diagnostic_01 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build86/manifest.json --occupancy-backend observer --observation-sources rgbd_lidar

One attempt, startup180s. No automatic second attempt on missing witness. Existing
runner owns launch/recorder teardown; retain exact process handle and re-poll it
on observation timeouts, never replace it. No source change during run.

Safety/evidence acceptance AND: STARTUP_READY, no dispatched cargo job, exactly one
clock, capture complete, stable package/root sources, teardown0/no residuals.
Source identities must remain observer/rgbd_lidar/native2cm/full recorded model.
At least one original self-mask status for each sensor establishes actual capture;
require raw/unmasked/status topic stamps and frames readable. A timing-cause
witness is minimum1 LiDAR REFUSED exact-time extrapolation status, with original
stamp and matching input retained. No refused sample -> timing_cause not_evaluated,
not invented failure or evidence that no timing issue exists. A status for another
refusal records that observed reason; do not rewrite it to TF. No success-rate,
per-unit reliability or whole-model mixed coverage claim from one readiness job.
Camera has no ULD-intersecting rays at startup by prior exact-TF audit; no camera
positive-ULD-coverage requirement or camera health inference from zero map changes.

## Dump matrix and budget

Boundary sensor/preprocess/self-mask -> map owner: retain T1 existing node statuses,
receipt timestamps/counts/reasons, T2 original raw/unmasked/masked point clouds,
RGB-D+camera info, TF/joints and receipts in existing512MiB sensor snapshot.
Failure trigger missing output or exact-time refusal; snapshot covers the bounded
startup interval, duration measured from actual rows. Node status original CDR,
frame/acquisition stamp (human decimal nanosecond display is unpadded; use original
point-cloud header for exact joins), row/hash and reason. Save source archive,
launch/model/config, argv/environment/revision/dirty, rootSHA/build qualification,
readiness and teardown. Max2GiB total; no deleting prior failures. Replay via
read-only SQLite deserialization with installed wire-schema hashes checked. Missing
status/TF/required matching input means incomplete causal evidence, not pass.

No behavior repair in this task. If actual TF timing cause observed, next separately
specify bounded exact-stamp waiting with no latest-TF fallback and test the actual
node using controlled delayed/missing TF before another full mixed scored job.
