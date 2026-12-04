# 2026-10-16 -- Measured prior coverage and long observation route

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn was progress. This turn analyzes exact saved inputs and performs two bounded non-scored acquisitions at 87b9f4b0. No code changes, no safety threshold changes, no goal completion.

platform_multiview02 exact volume has 11843 unknown,22357 free,0 occupied active cells. All 52 contacted voxel runs contain unknown cells (814 source cells), none occupied. Bounded contacts include camera143,payload922 and other rigid components. Saved 16 pairs cover only deep-side box centers x=.455,y=-.785..-.435,z=.65358. Conservative hypothetical payload AABB scan of589 floor placements found0 clear; this is not a proof that continuous placement is impossible and is not a tool/IK/route certificate.

coverage_side01 completes normal plus three additional certified observations and12 depth integrations; owner revision13,unknown32.2368%,11 occupied cells. Correct measured box height~.247m; prior still NO_VALID_GRASP. Bottom layer remains522/930 unknown (previous561/930). Acquisition-only ends before pick. Owned-process-group teardown works; no remaining dedicated-domain processes after run.

coverage_floor01 attempts high/side/lower observation sequence. Last certified leg has74 knots,duration94.103588041s,9437 certification samples; actual controller starts1792149539.3937, reportsSUCCEEDED1792149633.5990. Existing execute budget90s expires before completion; no low-view depth admitted. This is directly established duration/budget mismatch, not MoveIt exit or endpoint unreachability. J4/J6 cumulative travel7.2144/6.0800rad shows long branch change. All raw boundaries preserved. Teardown complete and domain empty.

Next actionable work: inspect observation route IK seed/branch selection and avoid a known over-budget trajectory at admission; seek nearer same-target branch without raising90s or relaxing certification. Then complete measured coverage and accepted noncentral grasp/full placement before performance evaluation. F1-F3 and all paired performance acceptance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/platform_multiview02/contact_volume_audit.json`
- `docs/status/evidence/placement_prior/g1/platform_multiview02/candidate_positions.json`
- `docs/status/evidence/placement_prior/g1/platform_multiview02/payload_scan_corrected_height.json`
- `docs/status/evidence/placement_prior/g1/coverage_side01/coverage_layers.json`
- `docs/status/evidence/placement_prior/g1/coverage_floor01/observation_duration_audit.json`
- `docs/status/evidence/placement_prior/g1/coverage_floor01/cert_boundaries/cert_request_3.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
