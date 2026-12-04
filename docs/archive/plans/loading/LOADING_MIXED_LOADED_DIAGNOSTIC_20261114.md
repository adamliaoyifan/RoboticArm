# One-box mixed sensor loaded-stage diagnosis

Parent LOADING-TOLERANCE-GO-20261113; S5-MIXED-LOADED-DIAGNOSTIC generation1;
base/plan4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9; owner eng/codex/gpt-6;
depends S5-MIXED-TF-DIAGNOSTIC (startup evidence capture passed; cause not observed).

## Scope and exact procedure

No source edits. The no-motion diagnostic had34LiDAR/16camera allFILTERED, so no
cause was established. Isolate one actual observed box through pick, carrying,
release and post-place view using unchanged full model/native2cm O/mixed ingress.
This is a focused diagnostic, not a replacement for floor/floor/stack acceptance.
One attempt; no restart after cargo starts. Startup180s; driver original single-
box budget; outer wall1200s bound. Capture overhead means no timing speedup claim.

Before launch check no foreign sim/bridges. Start one read-only evidence collector
on ROS_DOMAIN_ID7 before the runner; subscribe existing self_mask_status and
lidar_status, and unmasked/masked lidar and optical headers. It issues no service,
motion, TF or map writes and publishes nothing. Retain every original String CDR
base64 and per-cloud header/serialized digest in append-flushed JSONL, cap64MiB,
monotonic arrival and acquisition times named separately; final receipt includes
counts/cap/stop reason. Stop only this owned collector after runner terminal.
No independent clock publisher. Preserve raw T2 failure window via runner.

scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/o_mixed_loaded_diagnostic_01 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build86/manifest.json --occupancy-backend observer --observation-sources rgbd_lidar --start --capture-physics --capture-suction-inputs

Keep same source/model/Atlas, original release gap/payload/age/collision policy.
Qualify stable2166package inputs/current root bytes before and after. Preserve
revision/dirty/env/argv/source archive, all driver stage/native certificates,
actual contact/containment reference separate from online inputs, bounded raw
sensor window, complete selected suction inputs, owned process teardown.

## Decision-complete finite diagnosis

Count actual node reasons by sensor and loaded/released stage using recorded
execution event times. Require >=1 self-mask status and corresponding original
unmasked input per observed target failure. Exact-time TF cause is OBSERVED only
when >=1 REFUSED extrapolation status uniquely joins original input acquisition
stamp; other reasons recorded verbatim. No refusal => not_evaluated cause, not
pass/fail of the hypothesis. Missing required join/rawdata => incomplete evidence.
Do not attribute whole-job root from a different startup callback sequence.

Functional result separate: terminal COMPLETE/may_have_payload=false, measured
source observation, retained native whole-operation/model identities, forbidden
contact/enclosure audits, capture_complete and clean teardown. Failure is not
BIN_FULL. No continuous collision/reliability claim from finite sampled records.
Mixed witness separate: >=1 positive native accepted receipt each D555/Livox in
retained window, correct4pipeline/frame identities; missing modality not_evaluated.
ANDfinite gates reflect this case only, not per-unit reliability. No rescore.

## Dump matrix

T1 sensor ingest/preprocess/self-mask/map: statuses+counts/acquisition/monotonic
arrival continuously in64MiBJSONL; T2 missing output/refusal: existing512MiBbounded
raw/unmasked/masked/optical/TF/joints/receipts window, frozen before owned teardown.
T1 action/prepare/native/controller events original driver boundary journals; T2
failure retains full requests/responses/scene/map identities and selected suction
raw acquisition. T2 physical reference contacts/poses kept separately for audit.
Per-run4GiB total; no deletion/overwrite. Missing exact predecessor window is
explicit incomplete evidence, requiring capture adjustment before another case.
Inspect via read-only typed CDR/SQLite/status JSONL; hash inputs before/after.
