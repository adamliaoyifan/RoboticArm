# 2026-10-23 -- Release format repair and one complete-suite attempt

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User-authorized work delivered: plan015a5b90, product857292cb, evidence dacc207d. Shared schema-aware Pose_V text decoder replaces both count-seven parsers; omitted zeros, field order/numeric syntax and timestamp reset supported, invalid data rejected visibly, raw bytes preserved. No planning/envelope/physics policy or existing freshness/epoch threshold changes.

54 focused behavioral tests passed, colcon luggage_gazebo build and installed/source identity passed. Exact prior raw data yielded177 accepted poses including3 formerly dropped preloaded suitcase samples, no rejection. Startup-only rehearsal passed and tore down. One frozen n=3 suite then attempted2/picked2/packed1, stopped on box2 release pose mismatch51.973mm; box3 not_attempted, n=3 gate blocked. Box1 certified/executed8 legs, committed/verified/home,549.13s. Box2 certified8/executed4; decoder accepted its messages without errors. Suite726.1s, exit1; no second scored suite.

Box2 rejected cache stamp729.582s; independent raw sample729.616s matches declared position (rounded-record difference0.000000638m). Existing source permits any fresh cache sample after set_pose, without requiring a post-mutation sample. This supports a pre-update-cache race, but exact set_pose application timestamps and rejected full pose7 are missing: unique causal attribution/exact race replay remain unproved. Do not loosen5mm gate. Capture limitations: box1 raw byte-limited, plugin recorder600s deadline plus8503 write queue drops, empty contacts do not prove absence. Both original boundary replay manifests complete; release race evidence separately incomplete. All138 artifact hashes verified after primary copy (~314MiB); largebin retained locally and in primary, hashes inGit. Owned sim/bridges stopped.

## Verification

- With ROS Humble and primary/satellite install overlays sourced: `PYTHONPATH="$PWD/src/luggage_gazebo:$PYTHONPATH" python3 -m pytest -q src/luggage_gazebo/test/test_pose_text.py src/luggage_gazebo/test/test_release_pose_stream.py src/luggage_gazebo/test/test_kinematic_release.py src/luggage_gazebo/test/test_release_capture.py src/luggage_gazebo/test/test_release_failure_contract_driver.py`:54 passed.
- `colcon build --packages-select luggage_gazebo --event-handlers console_direct+`:pass; installed decoder/driver byte-identical.
- `PHASE2_STARTUP_ONLY=1 PHASE2_RUN_OUT=<evidence>/rehearsal_01 bash scripts/g3/n3_functional_run.sh`:pass,0 scored boxes.
- `PHASE2_RUN_OUT=<evidence>/live_01 ELFIN_RELEASE_CAPTURE_DIR=<evidence>/live_01/release_capture bash scripts/g3/n3_functional_run.sh`:one suite,exit1;2 attempted/1 packed,n=3 blocked.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/docs/plans/RELEASE_POSE_FORMAT_20261023.md`
- `docs/agents/discuss/2026-10-23_1024_release-pose-format-g1.md`
- `docs/status/evidence/occ_owner_b1/release_format_fix_20261023/REPORT.md`
- `docs/status/evidence/occ_owner_b1/release_format_fix_20261023/live_01/metrics.json`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/luggage_gazebo/pose_text.py`
