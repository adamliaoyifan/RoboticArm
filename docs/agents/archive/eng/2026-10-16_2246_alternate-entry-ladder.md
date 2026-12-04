# 2026-10-16 -- Alternate allowed entry ladder

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Diagnosed exact rotated_occupied_cycle02 entry failure. Required slot_approach region was empty. Offline production IK on the captured TCP target at required corridor height 1.1773113402892394 m solves 0/4 seeds for the first allowed heading and 3/4 for its allowed pi-symmetric alternative; final contact solves 4/4 for both. This is kinematic evidence only. Source established anchor preparation used only prior_targets[0], preventing entry search from exploiting the feasible alternative ladder.

03f22516 adds focused target_ladder preparation: when required entry regions are absent, try remaining synthesized allowed targets inside the same candidate deadline, reorder complete ladder first, retain all allowed targets and expose missing-region diagnostics. No target pose, grasp, clearance, budget or certification threshold changed. 94 graph/producer/helper tests and build pass.

One exclusive two-box live verification at the same .35 rad/seed1701 fixture stopped before planning with YOLO_NOT_READY. New dump captures RGB/depth/mask at the decision stamp (overlay missing, capture_complete remains false). Visual inspection shows suitcase fully in view; raw detector count zero and no self-body rejection. Does not establish detector root cause or validate planning fix. Stack stopped, domain 7 empty. Next use exact stored request in isolated native planning replay to test the route without waiting for another detector success; preserve the rotated perception failure separately. F1/F2/F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_anchor01/probe.py`
- `docs/status/evidence/placement_prior/g1/rotated_anchor01/result.json`
- `docs/status/evidence/placement_prior/g1/rotated_anchor01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/alternate_ladder_cycle01/dumps/perception/trial_00_YOLO_NOT_READY/color.png`
- `docs/status/evidence/placement_prior/g1/alternate_ladder_cycle01/dumps/perception/trial_00_YOLO_NOT_READY/trial.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
