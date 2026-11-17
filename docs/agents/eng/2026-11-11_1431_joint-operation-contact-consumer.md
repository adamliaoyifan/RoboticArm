# 2026-11-11 -- Joint-operation directed-contact consumer

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: 33a4e4fb
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Planning now consumes the actual directed-quality service and composes a shared
measured G for both ends. Root production candidate/provider/service and execution
adoption are still open; this is a verified prerequisite.

## Requirement

Bind measured domain/detection/model/query/acquisition and quality witness; never
re-yaw an accepted legacy point or turn footprint containment into seal permission.
Keep service quality ownership, actual fitted normal, no partial timeout result
and one in-flight backend request.

## Changed

DirectedContactPort snapshots requests and physical model, retains late in-flight
requests until terminal and records original CDR. Consumer checks exact query
sequence, full acquisition/domain/policy/sample identity, canonical per-query
receipt, finite proper rigid pose, actual UV/direction and full physical support.
Complete all-negative batches preserve individual diagnostics. Invalid batches
expose no contacts. Grasp conversion derives G once from measured world box/tool
and uses existing normal-aligned clearances with unchanged tool orientation.
Transform.from_matrix preserves proper measured rotations, including half turns;
it rejects malformed matrices rather than repairing them. Canonical receipt digest
is exposed by the perception result contract with byte-identical existing hashes.

## Verification

288 tests passed, one older opt-in native service fixture skipped. New native
DirectedContactPort-to-real-perception-service transport passed, preserving four
request/response CDR files, positive/absent-context outcomes and terminal executor/
node/context teardown; no external processes launched. Deterministic composition
uses 40 box-yaw/offset/height cases, four contact directions per case and four
place orientations per contact. Tilted normal and frozen attachment survive.
Tampered identity/query/order/pose/metrics/digest, rehashed bad pose, and rehashed
missing support reject without partial contacts. Timeout retains the backend slot
until its Future becomes terminal. Sixteen matrix branches/angles pass and four
malformed inputs reject. No deployment timing, capacity or success-rate claim.

Failed matrix-comparison run is preserved: test-only np.float64 basis vectors
violated the existing strict built-in-float contract. Captured matrices/source/
logs before converting those test vectors; no implementation gate was relaxed.

## Result

Directed contact consumer prerequisite committed at `6df7df34`. Next join is measured contact +
actual OCC-admitted placement + frozen geometry + place-path references into
OperationCandidate, then independent root preparation callback and execution
barriers. Existing ST-3 and ST-1 claims remain open. Old atlas unqualified; shared
scene cleanup remains unfrozen.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/contact_consumer_04/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/contact_consumer_03/matrix_failure/`
- `src/luggage_planning/luggage_planning/joint_operation_contacts.py`
