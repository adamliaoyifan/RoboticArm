# PAYLOAD-GEOM: measured geometry on the box instance + privilege isolation

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: open
- thread: `docs/agents/discuss/2026-09-21_1830_payload-measured-geometry.md`
- architecture: `docs/architecture/privilege_boundary.md` (normative)

## Summary

Recorded the measured payload geometry design, implementation boundaries, and
partial verification state; the work was still uncommitted when this note was
written.

## Decision

Box size had three divergent sources on the chain (selector measured /
motion occupancy sweep static params / MoveIt attached box GT spawn size).
User rule: chain modules get no privileged (GT/spawn) info; allowed only
for eval scoring, placement fixtures, GT generation, sim physics, viz.

Chosen structure (structurally enforced, not convention):

- `/luggage/current_box` schema 2 = `{schema, id, generation, measured}`.
  GT fields removed from the topic.
- New `/pickup_box_spawner/sync_detected_pickup_box` (SyncPickupBox +
  `expected_generation` CAS; `height_valid` required) backfills the
  measured record. Cleared on spawn/clear/finalize.
- GT behind `/pickup_box_spawner/get_current_box` (now + `generation`,
  `mass_kg`, `model_name`) for sim physics, eval, fixtures, viz.
- Vacuum attach: MoveIt geometry = measured (`scene_box_size`), refuses
  without it; contact gate / follow offset use pulled GT.
- motion_planner_node occupancy sweep payload: measured-first
  (`resolve_payload_wdh`), static params as conservative fallback;
  boundary records carry `payload_source`/`payload_wdh`.
- Drivers sync after pick authorization (run_trial, `_pick_carry`);
  place-only fixture syncs its perfect descriptor through the same
  channel; pack driver `_mass` reads the pull response.

## Files

msgs: `SyncPickupBox.srv`, `GetCurrentBox.srv`. Nodes:
`pickup_box_spawner_node.py` (topic v2 + sync), `vacuum_controller_node.py`
(+`vacuum_backend.py`), `motion_planner_node.py`, `scene_viz_node.py`,
`current_box_payload.py` (identity/measured accessors only),
`cargo_instance_tracker.py` (no model_name fallback). Drivers:
`pick_retreat_eval_driver.py` (sync helper + call sites, gt_model_name),
`place_smoke_driver.py`, `place_only_eval_driver.py`, `pack_eval_driver.py`,
`motion_occ_eval_driver.py` (suite `payload_measured` gate).

## Verification

- A0: luggage_planning+luggage_gazebo 587 passed, perception tracker 18,
  luggage_packing 100 (per-package runs; `test_ros_message_adapters.py`
  basename exists in two packages and cannot be collected in one pytest
  invocation — pre-existing).
- Rehearsal (non-scored, exclusive sim, teardown residual 0): sync
  0.507x0.360x0.247 onto gen 2; vacuum attach succeeded under the
  measured-only policy; transit boundary `payload_source:
  current_box_measured` with matching `payload_wdh`; suite
  `payload_measured: true`. Trial failed `PLACE_PLAN_transit` MoveGroup
  99999 — pre-existing MOTION-OCC open mode, unchanged by this work.
- Place-only fixture loop NOT verified end-to-end: dry-run P0 dies at
  ComputePlacement (`height_source=2` vs the 870c1ff `source != 1` gate)
  before `_setup_carry` — pre-existing at HEAD, filed as Q-20260921-2.
  The fixture sync code path is the same helper pair exercised by the
  rehearsal.
- Uncommitted (shared dirty tree with MOTION-OCC); see thread for the
  coordination note.

## Pointers

- `docs/agents/discuss/2026-09-21_1830_payload-measured-geometry.md`
- `docs/architecture/privilege_boundary.md`
