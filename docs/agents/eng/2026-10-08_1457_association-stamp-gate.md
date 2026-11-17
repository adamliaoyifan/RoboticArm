# 2026-10-08 -- Association gate uses one stamp, including a missing mask

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Source change in worktree `/tmp/elfin-st09-converge-i`. Not installed.
No simulation. The three-box run was not resumed.

## Summary

A pick on one stamp needs one target. One detection on that stamp is the
target. Several detections are one target only when that stamp's instance
mask has a positive id. A missing mask with several detections is the same
refusal as an all-zero mask. A detection count, mask, or size from another
stamp is not association. The detector reads the count from the joined YOLO
message and the mask from the cloud stamp.

An ambiguous sample, including one whose support already passed, waits
inside the existing window. When the window ends the stop reason is
`DETECT_TARGET_ASSOCIATION_AMBIGUOUS`. A later bound, support-valid frame
still authorizes inside that window.

## Tests

`python3 src/luggage_perception/test/test_target_association.py` 12 passed.
`python3 src/luggage_planning/test/test_pick_authorization.py` 25 passed.

## Pointers

- `src/luggage_perception/test/test_target_association.py`
- `src/luggage_planning/test/test_pick_authorization.py`
