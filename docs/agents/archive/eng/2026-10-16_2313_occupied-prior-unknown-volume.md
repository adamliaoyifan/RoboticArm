# 2026-10-16 -- Occupied prior rejection traced to unknown volume

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn made progress through a configuration fix and two-box run. This turn inspected clean b41e44b4 and performed offline exact-CDR geometry diagnostics only; no simulation, ROS services, product edits, scene mutations or threshold changes.

Second-box prior collision body IDs were joined to the exact GetCargoVolumeV2 response using the production vertical-run enumeration order. Seven target groups contact only runs containing unknown cells; one also touches a run with one occupied cell. Reported run-state totals describe entire merged obstacles, not exact contact points or independent failures. Stage 0 is the final box target in this request (no critical approach poses), so offset changes cannot remove payload overlap at fixed box placement.

Using the saved measured surface, exact box dimensions and volume, the existing solver yields 273 feasible 2D candidates. The unchanged 0.05 m-margin payload AABB ranking finds zero clear candidates. Its selected eight IDs match the captured prior trace. This is evidence of missing 3D clearance, not proof of physical impossibility; no OBB/full-arm or route success is claimed. The least-blocked candidate c017_019_f0_h0 has three unknown active voxels, no occupied ones: container centers (0.13,-0.01,0.555), (0.23,-0.01,0.555), (0.08,0.39,0.555) m, each a 0.05 m cell. Next acquire targeted real depth coverage and retry measured admission; never clear unknown cells synthetically or relax margins. Candidate ranking alone cannot certify these cells free.

Prior request/response, private scenes and volume suffice for these diagnostics. The generic failed-motion replay manifest separately reports missing last_boundary and capture_complete=false/replay_possible=false; do not describe the entire failed cycle as complete replay evidence. F0-F3 and performance remain incomplete. No live process started this turn.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/occupied_prior_geometry01/inspect_geometry.py`
- `docs/status/evidence/placement_prior/g1/occupied_prior_geometry01/result.json`
- `docs/status/evidence/placement_prior/g1/occupied_prior_geometry01/rank_candidates.py`
- `docs/status/evidence/placement_prior/g1/occupied_prior_geometry01/ranking.json`
- `docs/status/evidence/placement_prior/g1/shared_prompts_cycle01/dumps/trial_01_PLANNING_BUDGET_EXHAUSTED/replay/manifest.json`
