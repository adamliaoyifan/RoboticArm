# 2026-10-07 -- Route scene isolation review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of user-reported paired replay results; raw artifacts were not independently audited. No code change, dispatch, or simulation authorization.

The paired runs identify intra-route live-scene mutation before certification as a concrete mechanism behind the reported timeout. This is not evidence that the witness target is infeasible. Resetting between requests does not isolate carrying and unloaded legs within one request. The earlier GOAL_STATE_INVALID in multi-candidate Select remains unresolved.

Removing all occupancy from carrying is not an acceptable repair: the placement architecture requires current cargo occupancy for payload and arm sweeps. Establish one immutable request scene and explicitly derive carrying and released scenes, without allowing edge-building order to change certification input. Previously placed cargo persists in both states; attachment and the newly released box change at release.

Before changing performance behavior, audit the frame_id and transforms of snapshot-cell objects. Container-local coordinates are valid with a matching container frame; they are wrong if submitted as world coordinates. Also verify map vertical encoding before interpreting the reported 0.0-0.3 m cell extent. The report alone does not establish a frame defect.

Suggested bounded verification: compare scene object identities, geometry, transforms and attachment state before/after each edge build; certify identical carrying scenes before and after unloaded builds; require order-independent verdicts and unchanged baseline live scene. Test an occupancy-only obstacle on a carry path to prevent an unsafe speedup. Then repeat the paired full-route requests with the retained 2 s production certification budget; diagnostic timeouts are not collision verdicts. No online two-box resumption until these correctness and timing checks pass.

Model split between offline IK and collision checking remains a separate equivalence concern, not an explanation for the paired occupancy timing difference. Release fall distance and commit-ledger length no longer support the earlier suspected pose/map contradiction.

## Pointers

- `docs/architecture/placement.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- User-reported evidence directory: `g3_paired_scene_replay_20261007` (full repository path not supplied in this update).
