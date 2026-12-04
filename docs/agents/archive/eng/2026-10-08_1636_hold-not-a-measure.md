# 2026-10-08 -- A temporal hold is not a new measure

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Review: `docs/agents/reviews/2026-10-08_1627_st09-hold-instance-provenance.md`.
No simulation. `pickup_observe_hold02` stays a startup failure; perception
verification was not executed.

## Provenance

`observation_source_for_detections` returns `hold_track` when every cargo
detection is a `temporal_hold`. The detector applies that before the support
fit, so a fresh depth cloud does not relabel the frame as `measure`.
`pick_authorized` then refuses it, including when height is valid and the
support text is `ok`, and including when the hold carries a synthesized
instance id.

The gate copies `instance_source=temporal_hold`, the previous measured
stamp, and the target id onto the hold. The id is painted only on cargo
pixels inside the hold bbox. Background in that rectangle stays 0. A live
box and its hold share the live id. A new id is `max+1` and does not
overwrite an existing id. Two live boxes are not merged.

## Tests

`TestTemporalHoldInstance`: 9 passed.
`test_pick_authorization.py`: 26 passed, including
`test_hold_only_measure_does_not_authorize_with_a_synthesized_id`.

## SIGKILL

`dmesg` is not permitted. `kern.log` and `syslog` have no OOM or
`Killed process` line for 16:18–16:23. The launch log shows Gazebo and the
other stack processes exiting together with code -9. The cause is not
established. The stack was not restarted.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> `observation_source_for_detections` returns `hold_track` when every cargo
> detection is a `temporal_hold`. The detector applies that before the support
> fit, so a fresh depth cloud does not relabel the frame as `measure`.
> `pick_authorized` then refuses it, including when height is valid and the
> support text is `ok`, and including when the hold carries a synthesized
> instance id.

## Pointers

- `docs/agents/reviews/2026-10-08_1627_st09-hold-instance-provenance.md`
