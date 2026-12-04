# 2026-10-17 -- Fresh observation coverage enables rotated two-box prior rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn traced four critical unknown cells to ray subsampling. At clean e6e1affa, one serial unscored two-box simulation used the same yaw sequence (1.5708 then0), scene/catalog/template and existing bootstrap observation poses, increasing fresh frames from3 to8 per pose. Ray cap, terminal band, collision margin and planning/verification policies unchanged. All32 fresh acquisitions complete; four critical cells are free in both measured-prior volume snapshots. Measured prior returns20 choices at map33 and24 at map36.

Both cases adopt prior and finish8/8 legs, release, measured OCC confirmation and HOME. Exact CDR audit verifies selected target/actual attachment preservation and occupancy handoff33→36→39. First actual box-frame grasp XY(+57.874,+20.001)mm, second(+59.775,+3.819)mm. Post-place XY errors0.956/0.979mm. Driver/harness exit0; elapsed468.432s. All owned runtime stopped and domains7/8 empty. Raw verify_inputs are present, confirming instrumentation on the successful path only.

This is a functional rehearsal, not the frozen6-cycle F3, hardware F2, original fixed-goal F1 or performance comparison. The selected second-box goal differs from the failed fallback run; its47.3mm error was not reproduced or root-caused. No reliability or speedup claim. Goal remains active and incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_dense_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/rotated_dense_cycle01/dense_observation_audit.json`
- `docs/status/evidence/placement_prior/g1/rotated_dense_cycle01/two_box_audit.json`
- `docs/status/evidence/placement_prior/g1/rotated_dense_cycle01/cycle/prior-functional-evidence.json`
- `docs/status/evidence/placement_prior/g1/rotated_dense_cycle01/result.json`
