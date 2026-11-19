# O6 evaluator contract and product judge

Engineering only: no simulator or evaluator launched. Final source/build freeze,
rehearsal and all four new product cases remain root-owned and not_evaluated.

`packing_search_report.py` reuses the existing campaign classifier and then
requires the fixed original3/seed0/seed1/seed2 set, exact frozen profile bytes,
mixed original30 sequence prefix with cap10, and at least three successful
contiguous completions per case. Campaign owner completion cannot mask a seed
below three. Original3 additionally requires the existing product-success class.

The exact draft is `evaluator_contract.draft.json`; execution and timing argv are
in `commands.draft.json`. `argv_provenance.json` preserves historical argv/profile
identity and discloses the canonical reconstruction of GEN6 parent argv.
Root must finalize the pending build receipt, freeze the complete dependency
closure and commands, and issue a read-only evaluator dispatch. See
`docs/plans/PACKING_SEARCH_EVALUATION_DRAFT_20261119.md` for acceptance, minima,
stop policy, dump matrix, dirty-state rules and remaining freeze blockers.

Verification:17 affected pytest cases pass;9/9 real CLI controls pass. Controls
include healthy full10, bounded after3, missing case, changed prefix, incomplete
capture, owner-complete/product-failed, malformed completion prefix, contradictory
owner count and wrong owner identity. The owner-complete negative has mixed
counts10/0/10 and fails seed1 explicitly. No live reliability improvement is
claimed. `manifest.json` records exact commands, tested revision/dirty count and
source hashes. `controls_summary.json` gives per-control exit/verdict/rule
expectations and the SHA256 of `controls_receipts.tar.gz`, which preserves the
full fixture dependencies, configuration, stdout/stderr, argv and outputs for
both control passes. Original unpacked directories remain durable locally.

Reproduce with fresh output directories:

```bash
/usr/bin/python3 -m pytest -q scripts/production/test_packing_search_report.py scripts/production/test_qualification_campaign.py
/usr/bin/python3 scripts/production/test_packing_search_report.py --output /absolute/fresh/controls-input
/usr/bin/python3 scripts/validation/gate_controls.py --config /absolute/fresh/controls-input/controls.json --output /absolute/fresh/controls-result
```

Case→boundary→prevention: GEN8's serial owner legitimately completed all three
bounded search stops, while counts2/0/2 remained product incomplete. The owner
classifies safe terminal execution/capture, not the new first-three requirement.
The new report consumes those same receipts and adds the independent fixed
per-seed product gate. Controls qualify that consumer boundary; they cannot
prove raw sensor truth, source closure completeness, native safety or live
capacity beyond the existing qualified producer receipts.
