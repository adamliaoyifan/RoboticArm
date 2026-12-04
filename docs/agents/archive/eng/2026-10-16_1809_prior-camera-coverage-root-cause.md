# 2026-10-16 -- Exact depth replay identifies downward observation axis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Added offline inspection script at isolated commit 3ec05dc0; ran successfully
against all three captured clouds and exact-stamp bag TF, without ROS graph,
simulation, scene writes or motion. Camera origin in container_link is about
(-1.56148, 0.69328, 1.84403); optical +Z is (0.01235, -0.18511,
-0.98264). Thus portal_observe_sim points primarily down, not into container.
Only 389 of 14355 finite returns per frame pass the existing depth-ray admission
rule. Accepted endpoints span x about -0.745 to -0.034, y -0.301 to 0.399,
z 0.513 to 0.860. Three frames have essentially identical coverage.

This establishes an observation-pose problem contributing to sparse coverage;
it does not prove that changing that pose alone will satisfy all map or route
gates. Next compute camera-facing-opening pose candidates using existing
container_aim_utils and offline IK, then certify complete robot paths before
simulated acquisition. Do not rotate sensor extrinsics or label unseen cells
free. Current ray helper is a hull admission check; this diagnostic does not
claim independent aperture or mesh visibility certification.

CORE and F1-F3 remain incomplete; no offset pick/place or speedup claim.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_bootstrap03/depth_coverage.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/inspect_depth_coverage.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/container_aim_utils.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
