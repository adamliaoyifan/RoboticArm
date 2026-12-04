# 2026-10-01 -- Historical agent contract repair

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Repaired all historical mailbox and agent-document format errors reported by
`scripts/check_agent_contract.sh` without changing recorded implementation or
test conclusions. Removed three completed reply rows from the current mailbox,
normalized their closed threads, completed missing role-note metadata and
pointers, and normalized legacy status and Result values. The agent contract
checker now passes.

## Pointers

- `docs/agents/discuss/OPEN.md`
- `docs/agents/discuss/2026-09-15_2158_dynamic-suction-st3.md`
- `docs/agents/discuss/2026-09-29_2030_frame-st0305-review-repairs.md`
- `docs/agents/eng/2026-09-21_1910_payload-geom-measured-instance.md`
