# 2026-11-14 -- measured return candidate tolerance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-RETURN-PATH-REPAIR
- base_revision: d47a345f99fa2a8eee3d0c0eecbad5819731b1a5
- started_at: 2026-11-14T01:41:47+08:00
- completed_at: 2026-11-14T02:08:44+08:00

## Summary

Exact rejected empty return state reproduces static ULD/link3 collision. Caller
retains invalid candidates and boundedly tries same goal;capture stop and explicit
recovery-config wiring fixed. Full-model new revision success remains unproven.

## Requirement

Generation2 supersedes gen1 with source-established/native-measured candidate
failure and valid alternatives. No timing/margin/model/perception policy tuning.
572source/68installed finite conformance,12package build,230installed parity checks.

## Changed

Cohesive operation_motion helper and diagnostic driver;physics_reference expected
stop EOF classification;simulation explicit frozen policy forwarding;closest docs,
installed import check,raw behavioural and recorded-candidate transport tests.

## Verification

Exact commands/results in RETURN_CANDIDATE_REPAIR_REPORT.md. All failures retained:
EOF fixture missing PIPE,actual requested-stop failure,and old Action fixture port
signature. All7exact native state controls pass;3+3paired native diagnostic seeds
sampled,old path timing contribution remains unproven. native05:572pass/0skip;
build35:12packages pass;230install checks;installed01:68pass/0skip,origins installed;
source/capture drift[],all owned workers stopped,no new sim after run12.

## Result

pass at 2b32db763c11de7d760867abe41ccc8bbd691c02. Only scoped repair closes;new full-model three-box witness and
triggered view recovery pending. No G/O completion or reliability/speedup claim.

## Pointers

- docs/agents/discuss/2026-11-14_0141_loading-s2-return-path-repair.md
- docs/plans/LOADING_S2_RETURN_PATH_REPAIR_G2_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/RETURN_CANDIDATE_REPAIR_REPORT.md
