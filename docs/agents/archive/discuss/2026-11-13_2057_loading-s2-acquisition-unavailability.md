# 2026-11-13 -- loading-s2-acquisition-unavailability

- status: superseded
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-ACQUISITION-UNAVAILABILITY
- depends_on: S2-LOCAL-BRANCH-SEARCH
- revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- generation: 1
- plan_revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 20:57 -- codex/gpt-6

Separate per-acquisition unavailable frames from explicit revocation, preserving exact valid stationary handoffs with existing freshness checks; capture exact rejected message and verify recorded/native behavior.

## Pointers

- `docs/plans/LOADING_S2_ACQUISITION_UNAVAILABILITY_20261113.md`

## Open

- Separate per-acquisition unavailable frames from explicit revocation, preserving exact valid stationary handoffs with existing freshness checks; capture exact rejected message and verify recorded/native behavior.

## Claim -- eng/codex -- 2026-11-13 20:57 -- codex/gpt-6

- started_at: 2026-11-13T20:57:59+08:00
- claimed_generation: 1
- claimed_plan_revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- claimed_dependencies: S2-LOCAL-BRANCH-SEARCH=1

## Superseded -- reviews/codex -- 2026-11-13 21:01 -- codex/gpt-6

- transitioned_at: 2026-11-13T21:01:00+08:00
- old_generation: 1
- replacement: 2026-11-13_2100_loading-s2-acquisition-unavailability-g2.md
- reason: Before tests, actual old invalid frame found to lack model hash; acceptance must distinguish unchanged unscoped revocation from corrected producer scoped preservation.

## StopAck -- eng/codex -- 2026-11-13 21:01 -- codex/gpt-6

- acknowledged_at: 2026-11-13T21:01:00+08:00
- reason: No test/live process started; partial owned implementation retained for same-owner generation2; old raw replay will not be misrepresented.

