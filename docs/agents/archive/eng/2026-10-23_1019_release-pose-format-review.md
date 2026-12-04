# 2026-10-23 -- Release pose reader and evidence format review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only review; no product change or simulation. Installed msgs8 proto3 schemas establish Pose_V.header.stamp and repeated Pose(name,id,position,orientation). CLI stdout is Protobuf text, not JSON or serialized binary. Both live ReleasePoseStream and offline parse_pose_stream_sample append explicit numeric fields and require seven values, so omitted zeros are rejected and reordered fields may be misinterpreted. Numeric regex also excludes uppercase E and explicit positive exponents; per-message stamp components are not reset, so omitted zero timestamp components risk carrying prior values. Existing parser tests spell out zeros; cache freshness tests largely inject cache entries directly.

Proposed contract for discussion: schema-based, field-aware decode shared by live/offline; decode omitted scalar zeros within established message structure, reset timestamp per message, preserve explicit model identity and simulation time, validate finite coordinates and nonzero valid quaternion. Missing message/header structure or malformed/truncated input must remain distinguishable from valid default-valued scalars; never synthesize identity orientation from an all-zero quaternion. Framing must handle arbitrary recorder chunk boundaries. Preserve freshness checks and produce named parse rejection diagnostics instead of silently conflating them with no_message. No implementation choice finalized.

Recorder poses.raw/contacts.raw contain exact CLI stdout bytes, not binary Protobuf. chunks.jsonl indexes byte offsets/lengths and host wall/monotonic receive times, not message boundaries. events.jsonl contains driver events and ROS timestamps. manifest.json contains limits, byte counts, EOF, exit codes and interval; ready.json proves reader startup only. trials.jsonl/trial.json contain derived verdicts and selected evidence, not a raw pose archive. Last topic probe raw_pose.txt is the same CLI text form, with three messages; target pickup model remains absent from that startup-only capture. Raw must stay immutable; any normalized schema should retain provenance and named pose fields with explicit quaternion convention.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/place_smoke_driver.py:620`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/place_smoke_driver.py:713`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/luggage_gazebo/release_capture.py`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/test/test_release_pose_stream.py`
- `/usr/include/ignition/msgs8/ignition/msgs/pose_v.proto`
- `docs/status/evidence/occ_owner_b1/release_pose_publication_20261023/raw_pose.txt`
