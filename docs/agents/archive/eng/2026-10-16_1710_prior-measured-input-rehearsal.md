# 2026-10-16 -- Measured prior input rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint 785bfeac adds opt-in bounded exact prior boundary capture, dynamic suction mode launch wiring, and one-cycle non-scored rehearsal support. 46 focused tests pass, 2-package build succeeds, offline launch expansion produces the actual detector dynamic parameter. One exclusive non-scored simulation reached the real prior request but adoption failed: map revision 1 is static_empty (not a confirmed measured snapshot), and the legacy detector returned zero suction candidates. Ordinary fallback then exhausted its 60 s full Select budget, retaining payload and not completing placement. No prior recovery or efficiency claim. Exact prior request/response and raw scene/topic bag retained; complete Select is currently JSON diagnostics only, so add exact CDR capture before repeating that failure. Sim and bridges fully stopped. Original rehearsal result ok referred only to startup; diagnosis.json explicitly marks functional failure, and future harness verdict now includes driver failure.

The capture regression caught an accidentally inserted recorder call in the prefetch timer; removed before checkpoint, 46 tests pass. The used installed node is preserved in run evidence; that run had prefetch disabled. Existing dynamic mode is exposed without changing its thresholds. Next work: normal settled observation to acquire measured OCC, exact Select capture, then measured candidate + actual offset/full-route test. CORE and full goal remain incomplete; no scored cases consumed.

## Pointers

- docs/status/evidence/placement_prior/g1/cycle_rehearsal01/diagnosis.json
- docs/status/evidence/placement_prior/g1/cycle_rehearsal01/prior_boundaries/boundaries.jsonl
- docs/status/evidence/placement_prior/g1/cycle_rehearsal01/cycle/rehearsal-evidence.json
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
