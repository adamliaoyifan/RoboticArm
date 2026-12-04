# 2026-09-15 -- PF-R7 G9 spawn-wiring review and dispatch

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

G8 evidence confirms a launch-wiring defect rather than a missing controller
manager: RSP returned a 22613-byte URDF, but `_on_exit_zero` did not schedule
the S20 create action, so the in-Gazebo plugin and its manager never existed.
G9 is approved and dispatched from `85168758f2f1bb691a959fd5f5239f9a8c4d4a3f`
to replace the identity matcher with stock `OnProcessExit` edges, preserve the
plugin as the sole manager owner, correct post-stage-1 failure reasons, add an
ordered-log regression/fail-fast gate, and run at most one scored campaign.
The approved plan revision is
`cf2a01f9f3bd212db043b5df7dc10c2a47f4f786`.

## Acceptance

- Offline regression proves the stock event chain `wait_rsp -> S20 create ->
  wait_cm -> JSB -> arm`, proves no standalone manager exists, and rejects
  missing or out-of-order `wait_robot_description: ok`, `spawn_robot: create
  S20`, and `Received URDF from param server` markers.
- After stage 1 succeeds, missing spawn/plugin receipt is classified as
  `robot_spawn_missing` / `plugin_urdf_not_received`, never as an RSP timeout;
  the 2 s / 10 s fail-fast gates prevent an empty 30 s manager wait.
- Hash-locked G7 input, exact workload, `0.20 / 0.95 / 1.4 s / 8.000 s`, G4,
  C2, evidence-health, restart, single-campaign, and zero-residual bars remain
  unchanged as specified in the committed plan.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R7 G9 | `cursor/grok-4.6` | `PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10` | `85168758f2f1bb691a959fd5f5239f9a8c4d4a3f` | Launch wiring, startup classification/evidence, and one scored campaign | Full committed-plan acceptance | Focused suite x3, launch wiring regression, Gate4 37, RSS 10, strict replay, bounded live | Clean passing descendant plus G9 evidence root |

## Risks

- Stock `OnProcessExit` is intentionally required on the two broken edges;
  readiness still must distinguish a helper failure from a successful stage.
- `robot_spawn_missing` is deterministic and non-restartable.
  `plugin_urdf_not_received` may use the one pre-case restart only when every
  G8 identity, capture, clock, teardown, and zero-residual precondition holds.
- G8 has exhausted its launch budget and is superseded; it must receive no
  third launch. The claimed G8 owner must acknowledge the stop before its stale
  queue entry can be removed.

## Pointers

- `docs/plans/pf_r7_generation9_robot_spawn_wiring.md`
- `docs/agents/discuss/2026-09-15_2210_pf-r7-generation9-robot-spawn-wiring.md`
- `docs/agents/discuss/2026-09-15_2113_pf-r7-generation8-bounded-infra-restart.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g8/rev_85168758f2f1bb691a959fd5f5239f9a8c4d4a3f/live/startup/attempt_2/ready.json`
