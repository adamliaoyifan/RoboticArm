# 2026-10-17 -- Original-size measured suction candidates acquired

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit cd1e891d restores explicit historical inch20 (0.35,0.53,0.22 m) baked mesh support without changing the default catalog. Both visual families have unique URIs and generated assets. Loafbrr collision STL SHA equals the historical baseline (2680f1094c4bfa4b0608a01c6767009194ce28e575fe7788d897e4d83fff3567). Existing six model SDFs were preserved after generator inspection. Asset/size tests: 36 passed; description and Gazebo builds passed. Initial test collection without ROS environment failed, then sourced-environment run passed; manifest expected-count test updated to cover all eight assets.

Exclusive original_geometry_acquisition02 at clean cd1e891d reaches intended acquisition-only stop after new real sensor detection: four suction candidates admitted by production measured_detection_view/candidates_for_prior, all bound to world/stamp 59.071 s/instance pickup_box_0001_inch20/generation 2. Prior returns 25 choices in 9.24196 s (cache miss), selected C032_032, box-frame offset (+92.884,-1.845) mm. Complete Prepare request/response CDR, scene, volume, collision boundaries and bag are preserved. Legacy harness exit 1/complete=false is preserved because PRIOR_INPUT_ACQUISITION_COMPLETE deliberately stops before pickup. No pick or placement executed; owned teardown confirmed domain7 empty.

The selected slot differs from the historical failed-edge target, so this does not pass F1 or prove original-edge recovery. It supplies previously missing measured contact candidates on the original-sized physical mesh; these are new measurements, not reconstructed historical observations. Next evaluate the measured candidate set against the original target and certify the complete route. F2 deployment, scored F3, and paired performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_geometry_acquisition02/acquisition_audit.json`
- `docs/status/evidence/placement_prior/g1/original_geometry_acquisition02/measured_detection.json`
- `docs/status/evidence/placement_prior/g1/original_geometry_fixture01/manifest.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_description/test/test_suitcase_visual.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
