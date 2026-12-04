# 2026-10-17 -- Measured workload classification audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn measured and removed repeated scene decoding cost (progress). This turn audits whether current successful two-box captures satisfy the six-case performance input classification. Exact Prepare request/response CDRs reconstruct production grasp transforms via candidates_for_prior and join every candidate trace to its measured source. Map33 has three accepted suction candidates with lateral positions approximately (87.998,10.126), (-62.004,-9.857), (17.996,-9.866) mm. Map36 has four: (20.221,-1.436), (70.221,-1.441), (-49.779,3.571), (-59.784,-51.428) mm. Closest distances to the box center are 20.522674 and 20.271727 mm. Neither request carries an exact centered measured contact.

Map33 includes a same-slot mixed-outcome case: one supported grasp collides between an OCC voxel and mid360_mount_frame while another grasp clears. This is real evidence that grasp choice changes tool clearance, but not evidence that a centered grasp fails or that offset is necessary. Map36 has no rejection in the 32 recorded rigid checks. Every screened slot in both snapshots has an accepted grasp, so neither supplies an infeasible workload. Rigid screening is not whole-arm route proof. The six-case benchmark remains unfrozen rather than assigning convenient labels to these observations.

Source inspection found center_suction_evaluation skips footprint validation and fabricates full coverage; it is unsuitable for manufacturing the missing measured center baseline. Next acquisition must validate the center against preserved measured surface data with the normal footprint evaluator, then run center and offset at an identical frozen target. An explicitly bounded infeasible target also needs preserved rejection evidence; timeout alone cannot establish unreachability. No code, runtime, safety policy or acceptance criteria changed. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/workload_classification_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/workload_classification_audit01/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_pick.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/suction_patch_evaluator.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
