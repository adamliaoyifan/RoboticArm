# 2026-11-11 -- Qualified stationary-box attachment

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-STATIONARY-ATTACH
- base_revision: 2cbe1397bf5ea806b0d59839bcd93d4792bf611a
- started_at: 2026-11-11T20:39:44+08:00
- completed_at: 2026-11-11T20:52:22.790997+08:00

## Summary

User confirmed pre-seal point selection and fixed sealed G. Qualify the explicitly stationary box through actual vacuum receipt and the real retained footprint owner, preserving both timestamps and existing physical age.

## Requirement

Exact parent plan8fd50f6a ST-4-STATIONARY-ATTACH functional AND gate, not reliability or production execution. No motion/release/map port, unchanged legacy zero-skew admission, immutable valid sealed relation.

## Changed

StationaryAttachmentEvidence ROS-free provenance; existing provider separate qualified entry and cross-entry sealed-rebind guard; StationaryOperationAttachmentPort joins original issued plan, actual vacuum typed fields, same-box frozen retention and actual full-cup/quality result. Architecture and interface inventory reflect the new consumer without declaring live frame migration verified.

## Verification

- Source-first Humble pytest new attachment, legacy D provider, execution/bindings and vacuum revision suites:69 passed; frame inventory/contract gate:16 tests+60 subtests passed (unit_02).
- Actual O + actual preparation/frozen services + three native MoveIt backends + real vacuum boundary adapter and synthetic actuator:21 passed (native_03); all4 native processes exit0 and both executors joined.
- cmake --install isolated prefix; changed Python byte parity and actual installed imports verified (st09 contract explicitly from workspace root).
- Native01 preserved identical-field/different-CDR-padding counterexample; canonical complete typed field receipt hashes now idempotent while retaining raw CDR for replay. Native02 then native03 pass; native03 adds strict version/unit/time-basis negatives.

## Result

Pass at aca85896aa1c35bae230c4eb6666ccd71eb0943b. Full ST-4 execution/driver/post-release O integration remains open; no full-cycle, deployment motion, speed or reliability claim.

## Pointers

- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-STATIONARY-ATTACH/summary.json
- docs/agents/discuss/2026-11-11_2039_joint-operation-stationary-attachment.md
