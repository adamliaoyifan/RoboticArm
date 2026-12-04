# 2026-10-17 -- Prior timing and overlap audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn produced complete two-box rehearsal evidence (progress). This turn audits its exact single-host monotonic boundary timestamps and generated CDR responses. The audit rejects ambiguous overlapping request/response pairing and checks measured-prior, pick-build, attachment and Select ordering for exactly two cases. No runtime or product change occurred.

Measured prior preparation is serial before pick-build: 7.109203122 and 9.444970901 seconds, zero overlap with pick-build/actual grasp. Template proposals were available, with matching ordering context but changed full scene and dimensions; neither measured result is a cache hit. Select roundtrips are 2.326175692 and 2.508901221 seconds. Attach-response to Select-response windows are 5.231076393 and 5.866555555 seconds, including intervening lift/retreat and setup; these are not pure stationary planning waits. Measured-prior request to Select response spans 22.420031855 and 27.246294449 seconds including pick work. Three cancelled templates consume 11.133958336 summed wall seconds; sums are not CPU or critical-path time. A final successful template has no following measured consumer in this two-box capture.

First measured prior performs 24 rigid collision requests (26,990,496 request bytes), 1.448632160 seconds summed client roundtrip, 0.678493410 reported service seconds. Second performs 32 requests (36,412,800 bytes), 1.896432994 roundtrip seconds, 0.936873033 service seconds. All responses complete. This localizes a substantial unaccounted fraction outside recorded collision service windows, but does not distinguish snapshot work, Python message construction/serialization, scheduling and opt-in capture overhead. No optimization or speedup is inferred without that breakdown. Both actual target/grasp outcomes remain the previously verified ones.

Next useful measurement is foreground preparation's non-service cost and whether template ordering meaningfully reduces it. Full paired benchmark still lacks classified inputs, whole-window resources, complete counters and formal functional prerequisites. Goal active; no F1/F2/F3 or performance gate is declared passed.

## Pointers

- `docs/status/evidence/placement_prior/g1/current_timing_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/current_timing_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/prior_boundaries/boundaries.jsonl`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/dumps/typed_service_boundaries/boundaries.jsonl`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
