# S3 source identity and coordinated wire migration

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-SOURCE
- generation: 1
- depends_on: S2
- base_revision: 06758a57efda28444067d142a4db1e8b50936aba

First S3 implementation unit;S3 itself remains open until common snapshot/input
ports and current O whole-chain regression. No G execution/default/perception/
collision margin/layout changes in this unit. Existing names preserved;no newV3.

## Product contract

OperationMapSource owns producer(observer|grid_g) and canonical string epoch.
Use existing admission.normalize_epoch with declared backend,never UUID-to-int/
hash. O positive uint64 decimal;G full UUID including leading-zero/all-digit UUID.
Source dataclass normalizes legacy Oint inputs at construction;stored/wire identity
is string. OperationMapSourceV2.epoch and PrepareJointOperationV2.expected_map_epoch
become string in one coordinated closure rebuild. Update owned real clients/tests,
not observer's native uint64 wire. Explicit conversion only in Oadapter after
backend validation. Empty/invalid/cross-backend sources cannot authorize Oreads.
Refresh/continuation retain producer as fixed identity,original source/acquisition
unchanged. Metadata reset/backwards/content-mismatch refusals survive migration.

## Acceptance and commands

Deterministic finite AND,not per-unit reliability certification:all named collected
cases once,0failures/errors/skips;required parameter row absent=not_evaluated.
New source tests cover Oint/leading zeros/maxuint64,overflow/zero/bool/missing,
Gdashed/uppercase/numeric-leading-zero UUID,malformed/intUUID,unknownproducer,
actual generated message CDR roundtrip both producers,unbound source,producer
change rejected in both refresh checks,request stringCDR roundtrip. Oadapter
behaviorally proves canonical string→native uint64 and Gsource performs0Oqueries.

Run via scripts/production/run.sh/test_source.py:existing admission epoch,observer,
initial source,preparation_refresh,runtime,issuance plus new mapping source tests.
All required branch assertions must pass,no literal source-text assertions.
Run current s2_stage_audit/gate.py in new evidence folders source/installed with
updated protocol test copies:524cases each;source/installed supplement34each.
Add actual observer-native module to cover native Olease/source/prepare and all
changed test fixtures. Native worker terminal receipt/exits0 required where workers
are started;ROS-only workflow retains its separate scope. Inspect installed import
origins/bytes against before/after source hashes. Reuse valid worker/model fixture,
no sim needed until remaining S3ports complete. Full Oregression at endS3not now.

First archive current generated luggage_msgs prefix and exact message/srv source,
with per-file SHA and runtimePYTHONPATH/LD_LIBRARY_PATH for old-CDR readers. Run an
old-source CDR replay probe before rebuild and repeat in separate frozen reader
process after rebuild;must decode unchanged uint64source. Old/new processes must
never mix message definitions. Archive<128MiB. Preserve current source/dirty/plan
hash before edits. `scripts/production/build.sh --evidence .../build_54_s3_source`:
all packages exit0,zero concurrent changes;check_install allpass. No running Gazebo
or product owner may use half-rebuilt closure;check active graph before rebuild.

## Evidence and failure capture

| Boundary | T1 | Trigger | T2 | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| Identity/CDR | declared producer,input/output,reason,Junit | roundtrip/refusal discrepancy | exact Python inputs/CDR/generated schema+source snapshot | one case | 4MiB/case | pytest exact nodeid |
| Oadapter/native owner | request/source/generation,elapsed | bad query/current or nonterminal worker | existing fixture native CDR/model/scene/exit receipts | one test fixture | 64MiB/case,512MiB/group | retained harness argv |
| Build/install | revision,dirty,hashes,origins | drift/import/build failure | build log and before/after digests | one build | 128MiB | build receipt/check_install |

Whole finite gate2GiB+128MiB archive cap;no sensor stream. Failed case artifacts
flushed before retry;no overwrite. Run manifests record exact argv/env/model/source
and tests/counts/timings,not just success. Missing artifacts/truncation/drift gives
not_evaluated. Keep foreign dirty files. Commit only source/wire/adapters/clients/
tests/closest normative contract. Role note records Gport/lifecycle still pending.
