# Sequential planning optimization 0–4: input gate blocked

## Result

Step0 attempted, not passed. Steps1–4 not executed: sequential dependency on a
complete current five-case preparation baseline is unmet. No product changes,
solver requests or simulation launches. Plan commit255b6e6d, product73844876.

## Observations

Both original runs three_box_lidar_cpp_03 and04 explicitly record suction input
capture disabled. Existing preparation_replay_inputs.py exported 3 and2 cases
but returned capture_complete=false with MISSING_EXACT_MEASURED_SUCTION_CAPTURE.
All five lack matching measured suction inputs. The source archives contain no
suction_inputs dataset (the similarly named deviation_record is an unrelated asset).

Read-only SQLite header scans of all16 sensor_window shards found zero matching
acquisition timestamps for the five cases in raw/preprocessed depth or camera info.
Nearest raw depth offsets are 4.092/549.384/805.662 s for03 and3.630/260.700 s for04.
These are not equivalent observations and cannot reconstruct the original samples.
The original evaluator also requires top plane labels, instance mask and transform;
a domain digest or detected box dimensions alone cannot substitute for these.

## Scope and recovery

This is an evidence availability failure, not planner failure. No speedup measured.
Do not silently substitute older complete fixtures or synthetic suction samples.
To resume the exact matrix, supply an independently archived matching suction
capture with identity/generation/stamp and original digest verification. If none
exists, a new prospective five-workload collection must become a separately frozen
baseline; it cannot be claimed as replay of these historical five workloads.
Native529 requests remain available for independent experiments, but they do not
satisfy the missing full-preparation baseline. User requested sequential0–4, so
no later-stage product optimization was silently substituted for completing0.

## Evidence

- input_gap_audit.json: identities, capture flags, archives and recording paths.
- sensor_stamp_recovery_audit.json: exact matches and nearest timestamp deltas.
- inputs03/manifest.json and inputs04/manifest.json: original export failures.
