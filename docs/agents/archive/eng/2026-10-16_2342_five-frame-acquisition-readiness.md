# 2026-10-16 -- Five-frame acquisition closes known gaps; readiness refusal preserved

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn produced two-box motion evidence with second prior refusal. Exact depth/TF replay this turn identifies valid rays for all five remaining cells, primarily sampling phases 3 and 4, while three portal acquisitions stop at phase 2. Commit 02ae53f8 adds bounded 3..8 fresh samples/view to unscored bootstrap, default 3 unchanged, harness forwards the argument. 29 binding/target/observer tests pass and Gazebo build passes.

five_frames_acquisition01 at 02ae53f8 used five samples/view: 20 distinct strictly increasing stamps, all five target voxels FREE in owner volume revision 21, prior READY with 28 choices (9.222 s). It deliberately ends before pick/place; original PRIOR_INPUT_ACQUISITION_COMPLETE / legacy harness exit 1 preserved. This proves measured coverage, not placement or performance.

Full five_frames_cycle01 then failed before the first observation movement/box unit: GOTO_LEG_FAILED:PEER_LEASE_EXPIRED readiness. motion_planner reports scene_manager gap 2.509 s and vacuum_controller gap 2.207 s under existing 2 s leases. Root cause not isolated among sender/transport/receiver scheduling; do not blame prior or loosen lease. Exact GoTo request/response and launch logs preserved. Existing bag omitted runtime heartbeat topic; c68242d5 adds it to subsequent acquisition bags (syntax/diff checks pass). Bag delivery alone cannot prove a peer's reception. Next non-scored readiness rehearsal with capture, then complete two-box verification.

Both owned stacks stopped and domain 7 verified empty. No hardware execution. Functional F0-F3 and efficiency/performance acceptance remain incomplete. No success-rate or speedup claim.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/remaining_rays01/replay.py`
- `docs/status/evidence/placement_prior/g1/remaining_rays01/sampling_replay.json`
- `docs/status/evidence/placement_prior/g1/five_frames_acquisition01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/five_frames_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/five_frames_cycle01/dumps/typed_service_boundaries/0004.cdr`
- Isolated product commits `02ae53f8` and `c68242d5`.
