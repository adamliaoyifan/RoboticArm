# 2026-10-16 -- Camera-facing observation proposals

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Isolated commit d0047a6f adds bounded offline camera IK proposal and native
whole-robot endpoint collision checks. Current expanded world-rooted model,
scene config hash and all 24 attempts preserved. Three eyes, two look-at
targets, two optical rolls and two seeds produce 24 successful IK solutions
(not necessarily distinct). All pass joint bounds and collision checks against
the exact depth_bootstrap03 baseline scene. Native checker requires container
and pedestal geometry and unloaded robot; no ROS graph or execution.

Proposed candidate 11 minimizes raw squared joint displacement from pickup
observe among this bounded set. Camera eye in container frame is
(-1.4,-0.27,1.3), forward is +X. Proposed YAML is evidence-only, not installed
or executed. Native compilation and actual preserved-scene execution pass;
no complete connecting path, current-scene validity or depth coverage proven.
Next certify and execute the observation path in an exclusive non-scored sim,
then inspect measured coverage and prior response. CORE/F1-F3 remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/observation_ik01/result.json`
- `docs/status/evidence/placement_prior/g1/observation_ik01/collision.log`
- `docs/status/evidence/placement_prior/g1/observation_ik01/robot_poses.proposed.yaml`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/find_observation_candidates.py`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/observation_check.cpp`
