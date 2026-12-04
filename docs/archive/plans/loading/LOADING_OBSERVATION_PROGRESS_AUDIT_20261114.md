# O/G observation progress evidence audit

Parent LOADING-TOLERANCE-GO-20261113; subtask OBSERVATION-PROGRESS-AUDIT generation1;
base/plan 4b66f98d520960320d906d3c0cfb1302fa2f87ed; depends S3-O-REGRESSION. Evidence-only offline component.

## Purpose

Explain measured G04age refusal versus O28second-box admission without changing
map-age/static-premise policy. Separate accepted input points, intersecting rays,
updated native cells, source observation progress and map content. No perception,
mapper, planner or gate change; no new simulator or ROS node.

## Workload and procedure

Read-only SQLite sensor_window captures in g_full_model_04 and
o_measured_support_28, only physical_input_status/observer receipts. Retain all
matching serialized records, their topic/schema/timestamps/SHA, decoded summaries,
source/build/revision provenance, and code excerpts from their frozen archives.
Freeze original bag metadata and SHA256ofeach input DB. Decode generated
messages only after custom schema checks against each recorded archive for any
custom type used (O UpdateReceipt+SnapshotIdentity); std_msgs/String standard.
No entire image/depth topic decode, GT or database writes. Preserve actual window
bounds; these final snapshot windows cannot prove earlier box2Ocoverage.

Read all relevant records (finite census, no resampling). For each backend report
count/timewindow/statuses and data sample count. G:inputcounts/depth_detail/status/
reason, zero/nonzero hits+free cells. O:free_keys/hit_keys/changed_keys/status and
source stamp. Check status/field consistency; retain unknown schemas and missing
fields as explicit incomplete, never assume zero. Bare global time advancement
cannot certify regional coverage. Source mechanisms must be cited separately.

## Acceptance

Offline exit0 means hashes/decoding/census integrity only; does not mean backend
semantics agree. At least1message per backend for a corpus comparison, else
not_evaluated. At least1O INTEGRATED with zero free_keys+hit_keys to demonstrate
empty-coverage observation-time progress; otherwise not_evaluated for that branch.
At least1G VIEW_EMPTY with zero hits+free_voxels and rejected status to demonstrate
its refusal branch; otherwise not_evaluated. Report observed rates descriptively,
not independent sensor trials/success reliability. Error/unavailable states remain
visible. No changing thresholds, adapters or production artifact being reviewed.

Evidence root .../20261114/observation_progress_audit/ (fresh), driver script
inspect_recorded_progress.py, exact command production/run.sh /usr/bin/python3
<evidence>/inspect_recorded_progress.py. Save manifest/argv/environment/revision/
dirty/start/end/hash and result plus typed CDR rows, size budget64MiBexcluding
input DBs (read-only), matching-topic256KiBperrow. No node/teardown needed. Failed
analysis must retain exception and rows before another attempt. Repeat with fresh
output if reader repair is needed. Summary role note and runnable close on pass.

Result informs cross-box lifecycle design and common-input semantic contract;
it does not authorize a source policy change or complete S4/S5/parent.
