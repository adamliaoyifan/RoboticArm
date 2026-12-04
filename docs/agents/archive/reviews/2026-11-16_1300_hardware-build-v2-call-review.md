# 2026-11-16 -- Hardware pick build V2 actual call-path correction

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Follow-up call-site inspection corrects the earlier legacy-interface review: hardware_pick_driver creates a v1 BuildMotionSequence client and uses it for readiness checks, but its current actual pick session builds segments locally through PickSession/build_candidate_pick_segments; no call to TypedDriverAdapter.build_pick was found in current source. --frame-runtime selects typed probe/PlanMotionV2/vacuum, not automatic BuildMotionSequenceV2 invocation. TypedDriverAdapter.build_pick exists and can form the V2 request, but wiring it into the session would require deliberate changes and behavioral verification. Earlier claim that old driver's default necessarily fails at a v1 build call was unsupported; the evidence proves a readiness dependency, not that RPC call. No code changes.

## Pointers

- `src/luggage_planning/scripts/hardware_pick_driver.py:82`
- `src/luggage_planning/scripts/hardware_pick_driver.py:234`
- `src/luggage_planning/scripts/hardware_pick_driver.py:497`
- `src/luggage_planning/scripts/hardware_pick_driver.py:784`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:681`
- `src/luggage_planning/scripts/waypoint_generator_node.py:640`
- `docs/agents/reviews/2026-11-16_1230_legacy-interface-review.md`
