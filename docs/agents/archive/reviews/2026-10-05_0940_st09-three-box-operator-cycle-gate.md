# 2026-10-05 -- Three-box operator cycle gate

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Supersedes the 09:32 pixel-change proposal. New-box readiness is explicit
operator intent, not visual change: after returning to pickup observe, publish
an `OperatorPrompt` and wait for the matching one-shot `PickupReady` before
starting detection. Simulation spawns the next box only after acceptance;
hardware assumes the operator has placed the box before acceptance.

The post-command sensor gate checks acquisition ordering and identity, not
pixel difference. `hold_track` remains unauthorized and the existing 5.0 s
measured-geometry authorization window is unchanged.

## Acceptance

- Every cycle reaches pickup observe before publishing its prompt.
- Only the exact current request ID is accepted once; blank, stale, duplicate
  and wrong-ID confirmations cause no spawn, detection or motion.
- Simulation acceptance precedes spawn; detection uses acquisitions newer
  than the acceptance/spawn boundary and matching-generation semantic output.
- Hardware acceptance starts detection without a simulation spawn or RGB
  pixel-difference condition.
- A non-scored carryon-to-standard rehearsal obtains a fresh standard-box
  measured result before scored attempt 2.

## Risks

- The current M3 driver calls `spawn_next_box` directly after home. It bypasses
  the production `WAIT_PICKUP_READY` boundary and must not be used unchanged
  for attempt 2.
- Operator waiting must be outside detection timeouts; otherwise human delay
  will be misclassified as a perception failure.

## Pointers

- `docs/architecture/production_orchestration.md`
- `plan/2026-10-05_st09-three-box-quick-track.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/orchestration_contracts.py`
