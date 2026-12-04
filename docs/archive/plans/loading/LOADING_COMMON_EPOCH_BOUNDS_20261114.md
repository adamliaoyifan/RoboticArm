# Enforce the existing backend epoch encoding contract

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: COMMON-EPOCH-BOUNDS
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 0d85ec8e9ecc772ab1cfb570f38028b3f3355dd4
- depends_on: none

Independent repair to an existing shared codec, not dispatch of S3. S2 remains
open; object-level association question is pending. No G execution or source-wire
migration, no perception/planning/packing/margin change. User compact deepest
stacking notification remains in the parent plan; this unit does not tune ranking.

Measured probe source_port_inventory/epoch_probe.json accepts integer17 for grid_g
and2**64 for observer_o, contrary to admission.py's existing documented contract.
Fix only normalize_epoch: declared G requires a full string UUID; declared O
requires uint64 integer/decimal string. Preserve empty/whitespace missing value,
legacy undeclared-backend positive int/string, all-digit UUID leading zeros,
lowercase/dash canonicalization. Bool and other types remain invalid. No fabricated
zero, timestamp or backend and no additional runtime gate.

## Acceptance and procedure

Deterministic finite AND matrix, one invocation of every parametrized case in both
source and installed modes,0 failures/errors/skips. This checks conformance, not
success-rate or latency improvement. Each branch needs >=1 sample or not_evaluated.

- Before edits reproduce both illegal acceptances and valid leading-zero UUID;
  preserve module bytes/hash, revision, dirty list and exact values/results.
- G integers including0/17/large rejected; valid mixed-case/dashed/all-digit UUID
  strings preserved losslessly. O 0 and2**64-1 integer/string accepted, leading
  zeros canonicalized; negative/2**64/larger integers and strings rejected with
  EpochFormatError. Invalid types/formats rejected; missing string stays missing.
- Legacy undeclared-backend positive integer/string unchanged, including >uint64.
- Exercise actual ValidityObservation (constructor and JSON), MapObservation and
  AdmissionGate: legal O max and G UUID can plan/commit; malformed replacement
  cannot mutate an existing valid gate. Missing epoch cannot open admission.
- Run new luggage_mapping/test/test_admission_epoch.py plus existing packing
  test_placement_admission.py and mapping test_regions.py through production
  test_source.py. Preserve stdout/JUnit, input matrix/results and sources.
- Fresh production build52, unchanged source hashes during build; check_install
  allchecks pass. Installed test copies outside src, --noconftest, no application
  source override; assert module origins in install-production and exact source
  bytes before AND after pytest. Re-run same matrix; no simulator required.
- Review bounded diff, commit only owned source/test/closest architecture files,
  done role and Result evidence. Foreign dirty files never staged.

T1: commands,revision,dirty list,stage times,case labels/reason,source hashes.
T2: complete small scalar matrix,Junit/log,baseline/source snapshots,installed
origins,build receipt. No sensor data or GT. Root <=16MiB (excluding existing
build closure receipt); preserve failed attempt before any rerun. Missing capture
or source drift = not_evaluated. A deterministic test defect may be repaired with
original failure preserved, without claiming unexercised runtime coverage.
