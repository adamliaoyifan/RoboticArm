# 2026-09-18 -- Unqualified real-scenario packing designs

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Recorded the whole-repo successive-prior packing audit as architecture, not as
a code rewrite. A real cell does not know exact box size or exact free space.
Current `master` already has the worst loop: catalog or `GetCurrentBox` into
`ComputePlacement`, planned-slot cargo-map commits, no Humble depth integrate
or `VerifyPlacedBox`. Other branches do not add a worse oracle. No eng
dispatch until the user picks a remediation generation.

## Acceptance

- Findings stay findings until a later generation names metrics, tests, dump
  matrix, and `dispatch_ready: yes`.
- Eval GT as a score numerator remains legal. Eval GT as the payload of
  `DetectLuggage`, `ComputePlacement`, cargo-map commit, or MoveIt collision
  is a product defect.
- Humble pick TOP_ONLY with `height_valid=false` is honest. Requiring or
  faking `height_valid=true` to pack is not.

## Risks

- Closing `RS-8` without a place-under-uncertainty design will stall packing
  on every catalog-prior detection.
- Place-only and pack-eval currently qualify packing under perfect geometry.
  Changing those drivers without new gates will look like a score regression.
- ROS1 GT fallbacks (`RS-15`, `RS-16`) are unported but still copy-paste
  templates.

## Pointers

- `docs/architecture/real_scenario.md`
- `docs/architecture/placement.md`
- `docs/architecture/production_orchestration.md`
- `.cursor/rules/real-scenario.mdc`
- `docs/agents/discuss/2026-09-18_1140_real-scenario-packing-defects.md`
