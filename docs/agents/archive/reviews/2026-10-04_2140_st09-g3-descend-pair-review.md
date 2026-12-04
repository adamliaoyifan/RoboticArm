# 2026-10-04 -- G3 DESCEND pair implementation review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

The Run02 slot-64 replay satisfies the approved local pairing acceptance, but
the uncommitted implementation leaks hover anchors across slot candidates in
one request. Scope continuous goal generation and pair ordering to the current
candidate, add a two-candidate regression, rerun the focused tests and replay,
then commit before G3 Run03. Keep the unrelated container drawing rule out of
this commit.

## Acceptance

- Slot 64 first DESCEND remains same-heading and same-branch with Cartesian IK
  line fraction at least `0.95`.
- A later slot candidate cannot generate or rank a DESCEND using an earlier
  failed candidate's `slot_upper` node.
- Existing opposite-heading, cross-elbow, atlas, tool-down, and live-start
  fallbacks remain available.
- Route budget and `0.01 rad` retreat-start gate are unchanged.
- Focused route producer and graph search tests pass from the install overlay,
  and installed module hashes match source.

## Risks

- `DESCEND_BRANCH_TOL_RAD = 1.0` is a heuristic continuity rank rather than an
  explicit IK-family identity. It is acceptable for this bounded fix only if
  current-candidate scoping and the measured slot-64 ordering remain covered.
- Empty-scene MoveIt does not reproduce Run02 collision-scene behavior; the
  replay proves ordering and branch-continuous IK, not an in-scene route pass.

## Pointers

- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/grid_path_search.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_descend_pair_replay_20261004/replay.json`
