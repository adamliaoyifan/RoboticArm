# 2026-10-08 -- Temporal hold keeps an instance id

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Authorization is unchanged. n=3 was not run. The follow-up pickup
observation did not reach the suitcase: Gazebo exited with signal 9
during startup (`pickup_observe_hold02`). That run is not a reproduction.

## Instance association

`assign_temporal_hold_instance` runs after the temporal gate. A
`temporal_hold` paints one new instance id on its own bbox when that
region has none. A live box keeps its id. Two live boxes are not merged
because their rectangles overlap. The arm pixels from the 4.885 s frame
(image x 602-639) stay outside that bbox, so a bound hold no longer
includes them in the cargo selection.

`TestTemporalHoldInstance`: 5 passed.

## Self filter check

The extra points are at image y 73-230. `self_body_row_start_frac` 0.85
on a 360-row frame starts at y 306, so the bottom band does not cover
them. The mesh mask is the suction-panel STL set, a fixed mount in the
camera frame, not the arm links. Those pixels are outside both. This
case is a coverage gap of the current body set, not a measured TF error
of the panel. Projecting the arm collision meshes through the camera TF
at the image stamp is not in this change.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> `assign_temporal_hold_instance` runs after the temporal gate. A
> `temporal_hold` paints one new instance id on its own bbox when that
> region has none. A live box keeps its id. Two live boxes are not merged
> because their rectangles overlap. The arm pixels from the 4.885 s frame
> (image x 602-639) stay outside that bbox, so a bound hold no longer
> includes them in the cargo selection.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_1622_temporal-hold-instance.md`
