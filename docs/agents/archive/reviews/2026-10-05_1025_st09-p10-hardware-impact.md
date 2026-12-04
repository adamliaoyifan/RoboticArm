# 2026-10-05 -- P10 hardware impact

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

The P10 repairs touch shared perception nodes and therefore can affect hardware
runs, but they preserve the hardware safety contract when scoped correctly.
Epoch fencing only discards work acquired for an older identity. Exact-stamp
source association replaces an incorrect rate-limited label with the source of
the same acquisition; it does not relax authorization.

Keep operator waiting in the outer orchestrator. Do not turn the single-shot
`hardware_pick_driver.py` into an automatic multi-cycle loop as part of P10.

## Acceptance

- With no active epoch/identity change, epoch fencing is behaviourally neutral.
- After an identity change, pre-epoch in-flight work is discarded on both sim
  and hardware; it is never relabelled as the new object.
- Missing exact-stamp source metadata fails closed and never falls back to the
  approximately 1 Hz latest stats label.
- Replay the existing floor-box hardware bag through the changed perception
  path. Fresh measured frames remain eligible, hold frames remain rejected,
  and no configured/catalog height authorizes a pick.
- Hardware detect-only and plan-only paths pass before any live motion test.
- P10 does not alter ServoJ speed limits, motion planning, vacuum control,
  scene transforms, authorization duration or support thresholds.

## Risks

- A source-metadata transport that drops more often on hardware could convert
  previously accepted frames into fail-closed waits. Measure its availability
  and exact-stamp join rate in bag replay before deployment.
- Hardware producers that do not publish `/luggage/current_box` epochs need an
  explicit no-epoch path; they must not invent generations from arrival order.

## Pointers

- `docs/agents/reviews/2026-10-05_1018_st09-p10-hold-root-cause.md`
- `docs/architecture/production_orchestration.md`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/scripts/semantic_point_filter_node.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/scripts/luggage_detector_node.py`
