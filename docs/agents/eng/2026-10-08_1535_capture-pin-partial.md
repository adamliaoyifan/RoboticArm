# 2026-10-08 -- Capture writes partials and pins the first pair

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Review: `docs/agents/reviews/2026-10-08_1526_st09-capture-loss-correction.md`.
No authorization change. No simulation.

## Summary

`FrameCapture` writes from the components the caller already has. A missing
or late component becomes an incomplete directory with the reason. Pending
overflow and timeout do the same, and those directories are not deleted.
The first anomaly and the first control for an epoch stay. Later repeats
increment `repeats` and do not replace the files. Counts cover received,
matched, expired, overflowed, written, and write_failures.

The detector snapshots the joined YOLO message, the instance mask and depth
already in its stamp buffers, and a same-stamp color frame from the color
subscription it already owns. The filter no longer subscribes to YOLO a
second time to pair a bundle. Disk work is queued off the consume call.

## Tests

`python3 src/luggage_perception/test/test_target_association.py`: 16 passed.
Cases: omitted mask, delayed mask before timeout, timeout partial kept,
pending overflow writes the evicted stamp, ten later anomalies leave the
pinned cloud in place, write failure counted with a stub.

## This episode's long extent

Stamp 131.934 / 132.000, second box, pickup observation: unbound cloud
1.256 × 0.411 m, support unstable. The saved thin rectangle is stamp
77.485, during the first box retreat, cloud span 0.517 × 0.089 × 0.048 m.

## Pointers

- `docs/agents/reviews/2026-10-08_1526_st09-capture-loss-correction.md`
- `src/luggage_perception/test/test_target_association.py`
