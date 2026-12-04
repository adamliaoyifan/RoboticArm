# 2026-11-22 -- P1-P3 implementation and verification plan

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implement the user's P1-P3 goal from base `3adf5eb94b8c6e524d86071bee31342c94b824e7`, following the module-boundary review. Preserve current user work outside explicitly owned paths. One engineering owner implements and verifies the complete integration; no evaluator self-certification or scored run is part of this implementation task.

## Requirements

- P1: qualified, candidate/map-bound observation needs; guarded pre-pick observation; actual ROI evidence gain; fresh detection/map preparation; one task-scoped recovery allowance and bounded termination. Ordinary incomplete search must not automatically request movement. Reuse existing view geometry and runtime safety authorities through narrow adapters.
- P2: source-owned partial empty-region verification with explicit instance, geometry, structural identity, source, acquisition/expiry and uncertainty. Preserve sensor occupied, support invalidation/idempotence and checkpoint safety. Missing evidence never fabricates free space; current all-hull InitializeEmpty semantics are not silently repurposed.
- P3: deployment-sourced immutable structural model separate from convex hull; one conservative projection used by placement and full-arm collision; immutable blockers survive sensor misses and empty declarations, do not count as observed coverage and do not become cargo support. Bind projections/caches/plans to model identity and avoid repeated uncertainty inflation.
- Documentation/configuration expose real deployment input requirements. No simulator mesh or privileged object truth supplies online evidence. Keep optional unavailable deployment inputs explicitly unevaluated, and deliver executable schema/examples clearly marked fixtures.

## Implementation sequence

1. Add the structural-model/verified-region data contracts and owner composition, including persistence/invalidation and reader binding.
2. Integrate initialization configuration and owner RPCs without resetting integrated evidence.
3. Add observation-need production, focused pure P1 policy and cycle adapter; preserve existing pickup recovery semantics and a shared task allowance.
4. Update owning architecture, README/config guidance and focused behavior controls in the same change. Build/install affected packages and run installed-path controls.

## Acceptance

Each applicable behavioral control runs once with deterministic fixtures: healthy and negative cases must have distinct expected outcomes; all controls must pass with no skips. This is an AND over finite controls, with no population reliability or capacity estimate. A missing prerequisite is reported not_evaluated and cannot count as a pass.

- P1 matrix: ROI unknown-to-free gain; occupied discovery stays rejected; unrelated map changes give no gain; repeated/no-gain observation stops; guarded route refusal; stale/changed epoch; box identity change; held payload; deadline and motion cap; nested pickup/container recovery cannot renew budget; fresh preparation instead of old receipt reuse.
- P2 matrix: proper partial application; cell-boundary uncertainty erosion; sensor occupied preservation; structure exclusion; wrong geometry/instance/source; expiry/revocation; repeated ID conflict/idempotence; restart/checkpoint; cargo/disturbance invalidation; observed evidence counts unchanged.
- P3 matrix: non-convex rib inside legal hull; rotated box/frame handling; conservative voxel overlap; placement and full-arm scene see the blocker; no support authorization; miss/declaration cannot erase it; model mismatch and revision invalidation; intended margin applied once; missing/corrupt deployment model fails closed when configured.
- Run focused existing regressions for map adapter/initialization, pickup recovery, startup view and joint-operation admission affected by the change. Exact final commands, collected case IDs and elapsed times are recorded under `docs/status/evidence/p1_p3_implementation/20261122/` before closure. Use existing installed production environment and build/install parity tools; each offline command is bounded to 15 minutes and build invocation to 30 minutes. Failed attempts and logs remain durable.
- Product source changes require successful affected dependency build and zero install/source mismatches. Run each selected test suite once after final changes; repeat only affected failed/changed suites. Record actual counts rather than promising a historical number.
- No new scored live case is run by this task. Live effectiveness/full-cycle evaluation needs a fresh immutable product identity and decision-complete evaluator contract. Existing scored FAIL/not_evaluated verdicts remain unchanged.

## Pointers

- `docs/agents/reviews/2026-11-22_1708_p1-p3-module-boundaries.md`
- `docs/architecture/production_orchestration.md`
- `docs/architecture/real_scenario.md`
- `docs/architecture/container_geometry.md`
- `docs/status/evidence/packing_admission_repair/20261122/ENGINEERING_STATUS.md`
