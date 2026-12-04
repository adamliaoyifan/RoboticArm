# 2026-09-15 -- PF-R7 G7 infrastructure relaxation review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

G7 remains `inconclusive/infrastructure_invalid` and cannot be changed to pass. The live stopped in `wait_ready` with zero attempted cases, no geometry/recovery/C2 samples, no controller manager and no joint states. The same clean revision had brought the identical controller stack up successfully during scan immediately beforehand, which localizes the difference to startup/RMW service or relaunch isolation rather than the PF-R7 product thresholds. Reviews supports a higher-generation procedural amendment that reuses the hash-locked offline and nine-seed scan evidence, repairs/gates startup, and permits one new scored live; it does not waive controller/joint-state readiness or any product/C2 bar.

## Risks

- Without joint states, the articulated arm pose and camera TF chain are not a valid basis for world-frame geometry scoring.
- Increasing the 240 s timeout cannot create a controller manager after the robot-description request has already failed.
- A bounded pre-scoring restart must be restricted to zero-attempt, evidence-complete, whitelisted infrastructure faults on identical revision/config/seed hashes; otherwise it becomes unbounded retrying.

## Pointers

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/live/capture_manifest.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/live/launch.log`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/scan/launch.log`
- `docs/plans/pf_r7_generation7_deeper_standard_matrix.md`
- `docs/agents/discuss/2026-09-15_1600_pf-r7-generation7-seed-reserve.md`
