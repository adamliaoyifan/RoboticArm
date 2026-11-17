# 2026-10-08 -- Pickup observe: extra points are on the arm

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

One pickup observation, no grasp, sequence `standard`. A first launch
(`pickup_observe_capture01`) lost Gazebo with signal 9 before spawn and
was not a reproduction attempt. The observation is
`docs/status/evidence/two_box_confirm/2026-10-08_pickup_observe_capture02`.
Stack stopped. Authorization was not changed.

## Summary

The standard suitcase's first unbound frame is stamp 4.885 s: two
detections, `box` and `temporal_hold`, identical bbox `[215, 99, 435, 243]`,
instance mask all zeros, 10092 points, camera span 1.319 × 0.482 × 0.177 m.
The adjacent bound frame is 4.752 s: one `box` detection, instance id 1
(31680 pixels), 8931 points, span 0.658 × 0.433 × 0.049 m.

1251 anomaly points lie outside the control cloud along its long axis.
They project to image x 602–639, on the arm and suction cup, not on the
yellow plane. Every one of those pixels has instance id 0, so the instance
bind had nothing to keep. The label map was not in the detector buffer
(`not_in_buffer_at_consume`), so a class id was not sampled.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_1600_pickup-arm-pixels.md`
