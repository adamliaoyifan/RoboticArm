# 2026-10-17 -- Verification reproduction stopped by missing carried entity

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn repaired typed failure capture. One frozen unscored attempt at clean a41c5a2d repeats original3-frame observation configuration and yaw sequence, with900s bound. Startup and12 acquisitions pass; first measured prior adopts C068_030/c016_004_f0_h0. Four carrying segments execute, then DYNAMIC_BODY / no release pose stops the run. Gazebo reports the model absent starting before place planning, while attach had returned success; the release probe explicitly says model not found. The second box is not reached and47.3mm failure is not reproduced. Driver/harness exit1 in127.972s; all owned runtime stopped, domain7 empty.

Source-established gap: handle_set_p04_carry_filter deletes/recreates the same-name static model and accepts service success without checking actual entity readiness. Asynchronous lifecycle ordering is a hypothesis, not an established cause; exact delete/create boundary states were not captured. Next meaningful repair must measure readiness and prevent carrying an absent body, retaining physical model/pose/mask policies. No blind rerun or source behavior change this turn. Full goal remains active/incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_verify_repro_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/rotated_verify_repro01/failure_summary.json`
- `docs/status/evidence/placement_prior/g1/rotated_verify_repro01/missing_entity_excerpt.log`
- `docs/status/evidence/placement_prior/g1/rotated_verify_repro01/dumps/trial_00_DYNAMIC_BODY/replay/manifest.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/scripts/pickup_box_spawner_node.py`
