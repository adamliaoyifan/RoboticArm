# 2026-11-14 -- Bounded acquisition-time TF waiting

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-SELF-MASK-TF-WAIT
- base_revision: 4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9
- started_at: 2026-11-14T23:46:41+08:00
- completed_at: 2026-11-14T23:59:18.683067+08:00

## Summary

Repair measured LiDAR whole-cloud loss from TF arriving after the acquisition;
retain exact-time geometry and payload-state contracts.

## Requirement

Independent per-sensor bounded queues, nonblocking exact-TF polling, explicit
original-input drop diagnostics and no latest-TF, geometry or fusion changes.
User narrowed this run: stop after mixed O floor/floor/stack completion and
summarize; defer Atlas acceptance and depth/height-first policy discussion.

## Changed

Focused pending-cloud queue, native self-mask integration, truthful simulation
manifest, nearest sensor contract and actual installed-node tests.

## Verification

Baseline01 installed old binary reproduces delayed-TF failure (one expected
failure, raw original input/TF/status/config and pyc preserved). Final build88 qualified; earlier build87/native01 retained. Source01 and
installed01 each 125 collected/passed, zero failure/error/skip, including actual
installed-node cases. Package inputs unchanged and owned archives/runtime parity
verified. Next separate frozen mixed3box job.

## Result

PASS finite component; commit recorded in evidence commit.txt. No production
latency/mixed closure claim. Parent remains active until requested checkpoint.

## Pointers

- docs/plans/LOADING_SELF_MASK_TF_WAIT_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/self_mask_tf_wait/
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_loaded_diagnostic_01/REPORT.md
