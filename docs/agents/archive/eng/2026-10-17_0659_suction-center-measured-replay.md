# 2026-10-17 -- Measured suction center replay and two-box regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn added bounded suction input capture (progress). Ran one clean b08f9be3 exclusive unscored two-box rehearsal with --capture-suction and release diagnostics, unchanged rotated fixture and eight depth frames per view. Both priors adopted, both 8/8 motion legs, release, measured occupancy confirmation and HOME succeed. XY errors 6.925161/8.902699 mm, Z -0.824326/-0.885307 mm; preparation3.901876/3.985932s, both misses. Wrapper exit0 after386.731980s. Different motion paths/timing and opt-in diagnostics preclude an end-to-end speedup comparison. Exact target/attachment/occupancy chain audit passes. Owned sim stopped and domains inspected empty before offline processing.

Captured four exact evaluator frames per object (eight total). Offline observer records the pre-separation ranked list while delegating the unchanged production separator. Every accepted/rejected output reproduces the original exactly. In all eight measured frames, the height-map grid center passes footprint checks but is excluded by candidate separation/ranking. This contradicts treating absence in the published candidate list as proof of an unsealable center. Grid center is not necessarily the precise box-frame center, and this is suction support evidence, not collision/IK feasibility.

Important capture limitation: saved first-box stamps64.812..65.802s and second269.808..270.402s do not match actual selected detections66.462s and271.062s. Thus none of the eight frames can substitute for the exact selected prior input. All mismatches are explicit in the audit rather than hidden. Before another acquisition, change capture ownership to pin the detector response's selected frame from a bounded input buffer; merely increasing the first-frame cap does not guarantee identity. handle_detect and _frame_to_detect are the relevant binding boundaries. No product code changed this turn; formal six-case classification and F1/F2/F3/performance remain incomplete. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/suction_cycle_fixture01/console.log`
- `docs/status/evidence/placement_prior/g1/suction_two_box_cycle01/result.json`
- `docs/status/evidence/placement_prior/g1/suction_two_box_cycle01/suction_inputs`
- `docs/status/evidence/placement_prior/g1/suction_two_box_cycle01/two_box_audit.json`
- `docs/status/evidence/placement_prior/g1/suction_center_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/suction_center_audit01/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/scripts/luggage_detector_node.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
