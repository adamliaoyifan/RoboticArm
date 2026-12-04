# 2026-12-02 -- Spatial bound data and reference requirements

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User clarification: recordings enable replay, but independent references establish spatial accuracy; multiple sensors agreeing cannot exclude shared systematic bias. Recommend stationary single-sensor reference evaluation first, then each sensor and the actual fused map, with held-out validation. No experiment or product modification was performed in this clarification.

Required simulator reference bundle: timestamped actual settled object geometry and six-DOF poses, active container/base/sensor transforms, render and collision geometry identities (not assumed identical), alongside raw measured inputs, mapping configuration and frozen before/after states. Ground truth stays evaluation-only. Hardware references need independently measured object geometry and pose in a registered frame, with stated measurement uncertainty; command poses, catalog sizes and uncalibrated second sensors are not sufficient.

Acceptance must target false-free volume/full-cell clearance and enclosure violation, not only point RMSE or top coverage. Calibration fit and held-out assessment separate; observed maxima are not universal bounds. Existing SpatialFreeErrorModel verifies supplied identity/artifact hashes, not scientific validity or automatic derivation of the numeric bound. No arbitrary millimetre threshold or sample count approved here.

## Pointers

- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_planning/luggage_planning/joint_operation/settled_geometry.py`
- `.agents/skills/elfin-evidence-storage/SKILL.md`
- `.cursor/rules/debug-evidence.mdc`
- https://isg.nist.gov/deepzoomweb/resources/csmet/pages/kinect_camera/kinect_camera.html
- https://nvidia-isaac-ros.github.io/manipulation/getting_started/sensors/isaac_for_manipulation_camera_calibration.html
- https://github.com/ethz-asl/hand_eye_calibration

## Follow-up -- statistical parameters versus geometric bounds

Design can proceed before real measurements, but mean/variance or a single percentage are insufficient to qualify envelope reduction. Proposed separation: empirical error model (bias, covariance/tails, sample count, operating domain, reference uncertainty), qualification artifact (held-out coverage/confidence and configuration identity), then frame-qualified directional bounds for geometry consumers. Existing code consumes XYZ bounds in metres, not mean/variance. A percentage of box size differs from an error coverage probability; neither substitutes for the other. Statistical tolerance bounds remain probabilistic and must not silently replace the existing bounded-clearance semantics. Synthetic profiles can test mechanics without authorizing production shrink; invalid or out-of-domain profiles retain the conservative shape. No implementation change or risk threshold was authorized in this clarification.

Reference: https://www.itl.nist.gov/div898/software/dataplot/refman1/auxillar/tolelimi.htm
