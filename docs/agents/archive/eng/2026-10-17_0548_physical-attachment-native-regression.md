# 2026-10-17 -- Physical attachment native regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn made progress through product repair and red/green node-path tests. Frozen original rotated two-box sparse-observation fixture ran once at clean15772cde with capture-release. Both boxes completed8/8 motion segments, measured occupancy commit, native placement verification and HOME. First XY6.723mm/Z-0.915mm; second XY7.852mm/Z-0.832mm. The harness correctly exits1 after568.988s because second box did not adopt prior (reason:no measured prior); this is not complete prior functional acceptance. First adopted C064_030/c016_004_f0_h0. No gate changes or timing comparison. Owned teardown completed and dedicated domains7/8empty.

Source-hashed offline audit reconstructs the original physical model pose from admitted TCP and separately frozen relation to <1e-9 matrix error. Release physical rotation errors relative to registered goal are0.000191/0.000118rad; release XY errors relative to registered goal0.030/0.017mm. Native XYZ metrics still compare physical center with requested center without compensating away perception error. Raw model yaw now correctly differs from measured body yaw. First recorded container contacts appear0.104/0.103sim-seconds after recreation and lie at approximately floor Z0.529m; streams remain capped and do not prove absence of other contacts.

Second target XY is bit-identical to the prior failing release_contact_cycle01 target: (-1.9799991551498737,0.4849964737262039)m. Target Z differs by-0.023606mm due measured height. At that target, native XY error changes47.329→7.852mm and PLACE_VERIFY_XY is absent. This is direct single-run regression evidence for the body-axis repair, not repeated reliability or full contact-force attribution.

Remaining next work: obtain two-box prior adoption on the repaired physical chain (the earlier dense32-frame success predates this repair and cannot certify current behavior), audit exact maps/choices, then satisfy frozen functional and hardware gates before paired performance. Sparse-observation second-box prior rejection remains a separate issue; no success requirement is waived. Original F1/F2 input/acceptance questions remain unresolved, but useful native work remains, so goal stays active.

## Pointers

- `docs/status/evidence/placement_prior/g1/physical_attachment_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/physical_attachment_cycle01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_attachment_cycle01/physical_attachment.jsonl`
- `docs/status/evidence/placement_prior/g1/physical_attachment_cycle01/cycle/prior-functional-evidence.json`
- `docs/status/evidence/placement_prior/g1/physical_attachment_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/physical_attachment_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_attachment_audit01/comparison.json`
