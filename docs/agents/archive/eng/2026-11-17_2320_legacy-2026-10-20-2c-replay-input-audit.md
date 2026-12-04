# 2026-10-20 -- 2c replay input completeness audit

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Follow-up to the same-run offline trace. The user requested completeness
verification of 2c's 257-point driver segment before planning a bounded replay.
Every point has finite six-joint q/v and strictly increasing time; canonical
joint order and no truncation verified. All 257 accelerations and the original
header are absent; times were rounded to microseconds. Targeted inspection of
the same run's trials/segments files found no alternative trajectory or
acceleration fields.

Committed audit and a non-dispatchable replay draft at 550862ca on
agent/eng/integration-prior-g1. No zeros, inferred derivatives or other-run
fields substituted. Draft preserves the requested actual FJT capture,
source-stamped feedback, terminal-deceleration comparison, 60-second hold and
restricted interpretation. Full-field input gate failed, so no simulation or
replay launched; staging, speed, waits and settle gates unchanged.

## Verification

Python JSON audit checked all 257 point widths, finite values, order,
monotonicity, terminal velocity, missing field counts and input SHA-256.
Results are durable in 2c_field_audit.json. `git diff --cached --check`: pass.
No product code modified; no live tests run.

## Pointers

- Commit: 550862ca.
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/offline_trace_20261020/2c_field_audit.json
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/offline_trace_20261020/REPLAY_DRAFT.md
- docs/agents/eng/2026-10-20_1726_same-run-trajectory-offline-trace.md

## Historical provenance

Imported from `docs/agents/eng/2026-10-20_2c-replay-input-audit.md`; original SHA-256 `9507bcf9980b1c8f7a6b0ae1c3e30da1e4fca88e001c402fff8d16600fae0daa`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
