# Bounded RGB evidence association -- 2026-11-18

The user accepts the nearest RGB within one15Hz period, specifically the
observed67ms gap. This is an authorized evidence-policy change rather than
proof that a historical frame-loss mechanism was repaired. Frozen scope:
`docs/plans/RGB_CAPTURE_ASSOCIATION_20261118.md` at `bd3bcdd8`.

## Implemented rule

Only passive RGB context uses `rgb-nearest-15hz-v1`: choose the retained frame
with minimum absolute acquisition-time difference, inclusive67000000ns, earlier
on equal distance. This is one15Hz period rounded up to milliseconds. A future
stamped frame may qualify only if already retained at freeze; no wait is added.
Preserve original message bytes/stamps and report selected file, actual RGB
stamp, signed offset, policy, frame and hash. Associated context is not proof
of the exact RGB consumed by segmentation.

Depth, camera info, masks, cargo cloud and instance/generation remain exact.
The audit reconstructs required coverage from saved records, validates chosen
RGB CDR/hash/header/optical frame, and preserves actual consumed depth parity.
Conflicting chosen RGB stamps, absent/out-of-window input and incorrect frames
refuse. Exact gaps stay in `missing_at_acquisition`; the policy-based missing
set is `missing_required_inputs`. A late callback cannot change a frozen result.

The collector and audit share the selection implementation and required-topic
list. Product perception joins, geometry, motion, native attachment, retention,
memory and response budgets were not changed. Owning architecture and both
closest README files describe the exception explicitly.

## Verification

- `test_command01.json` freezes the actual production-wrapper/source-test argv:
  **56 passed, zero failure/error/skip**,13.28s. Case inputs and JUnit remain
  under `cases01/` and `tests01.xml`; source hashes unchanged.
- Healthy/negative official CLI cases cover exact/nearby RGB, inclusive67ms,
  just-outside boundary, missing/corrupt/duplicate RGB, wrong frame/stamp, missing
  exact depth/mask, and explicit old policy. Collector controls also cover
  earlier/later nearest selection, equal-distance tie, and immutable freeze.
- `gate_controls02/result.json`:2/2 controls pass. The evidence-only adapter
  invokes the actual audit CLI and maps COMPLETE/INCOMPLETE to generic PASS/FAIL
  vocabulary, preserving original audit, exit status and both output streams.
- `build01/manifest.json`:12 packages, exit0,7.39s, no concurrent source changes.
- `install_check.json`: **266/266** installed checks pass.

## Read-only historical audit

Both real CLI commands and outputs are preserved separately. The original
GEN4 run and its frozen FAIL_INCOMPLETE verdict remain unchanged.

| Policy | Exit | New audit result | Selected boxes |
|---|---|---|---|
| rgb-nearest-15hz-v1 | 0 | COMPLETE | 3/3 complete |
| exact | 1 | INCOMPLETE | box3 missing exact RGB |

Box1/2 associate exact RGB. Box3 target498697000000ns associates RGB
498630000000ns, offset-67000000ns, same `camera_depth_optical_frame`, rgb8.
The old archive has15 RGB frames in the one-second window; only the exact
selected RGB was absent, not the whole window. `original_evidence_identity.json`
confirms121 re-audit input/verdict files still match the original artifact SHA
manifest. No synthetic frame or new observation filled the historical run.

## Invocation errors and limits

- Initial install-check invocation omitted its required `--output`; argparse
  exited2 and performed no install action. Preserved in `install_invocation0.json`.
- Initial generic-control discovery used an incorrect truncated pytest directory
  pattern and created no matrix; the runner rejected the missing config. Next
  config used a guessed installed-module location and was rejected before cases
  ran. Both errors remain recorded. `matrix02.json` binds the actual production
  import location and passes; no product fix was needed for these setup errors.
- Evidence occupies about122MiB, under256MiB. Raw cases remain available locally.
  This is finite offline behavior and installation verification. No simulator,
  scored campaign, current-source full-chain qualification or reliability
  estimate was performed. Historical missing-frame cause and live overhead
  remain not_evaluated. Existing user-approved policy bounds are not a motion
  tolerance and must not be applied to production geometry joins.

Final code commit: `d866c5c6fb5b37b353dd1a6e21f1c3cff11537c9`.
