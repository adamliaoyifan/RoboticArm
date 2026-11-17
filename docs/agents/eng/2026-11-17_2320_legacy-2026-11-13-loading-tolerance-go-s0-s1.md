# 2026-11-13 -- Current production O baseline and failure capture

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S0-S1
- base_revision: 4f7f7b2045a093a189fdaa72cb6854003ecb6ead
- started_at: 2026-11-13T13:08:58+08:00
- completed_at: 2026-11-13T14:27:17+08:00

## Summary

Current production full-model O floor/floor/stack functional witness passes at
141aaddb with required selected-acquisition capture, message integrity and clean
teardown. Physical sampled envelope coverage remains FAIL (box 2, 3.994 mm).
This closes S0-S1 only; recovery/G/hardware/performance qualification is pending.

## Requirement

Execute the S0-S1 acceptance and dump matrix in the indexed local execution plan.
Preserve failure evidence, freeze actual installed inputs and inventory margin
ownership. Do not tune perception to simulation truth or infer real error.

## Changed

- deac3f79: existing production runner three-box support, bounded passive selected
  acquisition and separate physics reference capture, source-test helper wiring.
- 13111282: exact published acquisition/context handoff retained through transport
  latency; measured 198 ms latest-topic substitution removed without age/quality/
  geometry admission changes.
- e23288b0: physics capture starts after world readiness.
- 141aaddb: unavailable input metadata and actual typed ROS Snapshot acknowledgment;
  failed handoff is not claimed fixed solely because a later run passed.
- Existing unrelated dirty work was archived, retained and not committed.

## Verification

- `scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261113/build_04`:
  PASS, no source drift.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/loading_tolerance_go/20261113/install_after_three_box_03.json`:
  193 checks PASS.
- The exact executed runner/launch/driver command and profile are preserved in
  `o_three_box_03/manifest.json`; actual result
  THREE_BOX_PASS, capture complete, teardown 0, residuals empty.
- Focused commands and original outputs are in handoff_regression_01 (210 passed,
  25 skipped), handoff_native_02 (17 native passes) and handoff_capture_final
  (10 passes). Skips do not prove coverage.
- `python3 docs/status/evidence/loading_tolerance_go/20261113/audit_run.py docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03 --output <fresh-json>`:
  original execution result/source/message hashes PASS, all three acquisitions complete.
- `python3 docs/status/evidence/loading_tolerance_go/20261113/review_sampled_containment.py docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03 --output <fresh-json>`:
  sampled physical coverage FAIL for box 2, PASS_SAMPLED for boxes 1/3.

## Result

S0-S1 pass at 141aaddbc8d2dc64ce01a88d330fceca4b3eeeab under its baseline/capture
scope. No captured box contact overlaps a loaded interval; post-release support
contacts do not prove continuous full-robot collision freedom. Run 02 missing
observation-or-joints root cause remains unconfirmed. Overall goal remains active.

## Pointers

- docs/agents/discuss/2026-11-13_1308_loading-tolerance-go-s0-s1.md
- docs/plans/LOADING_TOLERANCE_GO_EXECUTION_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261113/MARGIN_INVENTORY.md
- docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03/REVIEW.md

## Historical provenance

Imported from `docs/agents/eng/2026-11-13_loading-tolerance-go-s0-s1.md`; original SHA-256 `84a041a5280aa52f048aa9dcf04efda4ca2917f12ff489041be26e3c697d50a7`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
