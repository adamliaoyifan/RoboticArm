# 2026-10-17 -- Exact suction input capture for center classification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn established missing central/offset/infeasible workload classifications (progress). Inspection of current_two_box_cycle01 shows support_geometry retains downsampled support/cargo points and fitted top, while the bag retains camera calibration but not the raw depth/instance-region inputs consumed by suction evaluation. These do not prove whether an absent center was rejected, skipped by bounded stage-two evaluation, or removed by ranking/separation. The evaluator samples a grid-center cell, which is also not automatically the exact measured box center. No center feasibility claim is made.

Commit b08f9be3 adds optional bounded exact evaluator-input capture at the detector's actual evaluation boundary and --capture-suction to the unscored rehearsal launcher. Default remains off. Captures include original depth, intrinsics, acquisition transform, instance region, plane labels/top, effective contact-model fields (including runtime overrides), output candidates/rejections and original integer nanosecond stamp. Limits: four identities, four distinct stamps each, eight MiB uncompressed arrays plus metadata per case; duplicate frames are omitted and existing output is never overwritten. Capture does not mutate the evaluator or authorize a new contact. Missing/capped capture remains incomplete evidence.

Behavioral round-trip test reconstructs the standard footprint evaluator from saved arrays/metadata and reproduces accepted/rejected records exactly; verifies byte budget and per-identity bound. Existing evaluator suite included: 27 passed, one opt-in SUCTION_LATENCY_TEST benchmark skipped. luggage_perception build and diff check pass. This test uses a rendered fixture, not a new measured center observation. No simulation launched this turn. Next bounded acquisition must enable capture and correlate its exact stamp/model with the chosen workload. Full acceptance/performance remain incomplete; goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/suction_input_capture.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/scripts/luggage_detector_node.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/test/test_suction_input_capture.py`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/rehearse_scene.py`
- `docs/status/evidence/placement_prior/g1/suction_input_capture01/tests.log`
- `docs/status/evidence/placement_prior/g1/suction_input_capture01/build.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
