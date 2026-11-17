# 2026-10-16 -- Automatic placement prior prefetch

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Continued CORE in `/tmp/elfin-placement-prior-g1`; overall goal remains active.
Added explicit hypothetical template configuration and automatic read-only
prefetch on a confirmed OCC snapshot. One attempt per snapshot, foreground
priority, generation-conditional timeout cancellation, and invalidation preserve
bounded work. Matching geometry can reuse slot proposals/order; measured grasps
are collision-checked again. Changed dimensions or snapshot regenerate slots.
Template success never authorizes pickup or executable route reuse.

43 focused tests passed. Expanded regression: 158 tests and 79 subtests passed;
colcon luggage_planning build succeeded. Actual ROS/native checker rehearsal
passed existing service gates and independently triggered 8 template choices
from a new confirmed snapshot without a Prepare call. Same-snapshot repetition
was suppressed; confirmation loss cleared the result; checker exited 0.
OCC was explicitly synthetic. No motion/simulation or actual pick was run.
This is wiring evidence, not full placement or performance acceptance.

Remaining: production full place caller integration, native complete route,
measured pickup/placement cases, exclusive simulation cycles and paired timing.
Current strict scene identity may reduce reuse during actual robot motion;
measure that before claiming useful overlap or latency savings.

## Pointers

- `docs/plans/placement_prior_g1.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/node_prefetch01/manifest.json`
- `docs/status/evidence/placement_prior/g1/node_prefetch01/result.json`
- `docs/status/evidence/placement_prior/g1/node_rehearsal03/result.json`

## Historical provenance

Imported from `docs/agents/eng/2026-10-16_prior-prefetch-progress.md`; original SHA-256 `a8f6c10feb05f7f6cb43d33f16e76e584ebaa818b009780454eb5b027ac6d69c`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
