# 2026-12-03 -- Theory-led optimizer learning direction

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested systematic theory and public modeling/constraint references
before further optimizer implementation. Reviewed primary teaching materials,
official documentation and upstream repositories. No source modification,
solver experiment or new qualification was performed.

## Judgment

Prioritize configuration-space/FK/Jacobian and curve semantics; path/time
separation; constrained optimization and sequential convexification; then
controller interpolation/tracking. Dynamics/torque/contact feasibility needs
identified robot/payload/actuator data before claiming physical guarantees.
Educational code is a reference, not an automatically deployable replacement.

Use the same small workload through original interpolation, optimizer seed,
optimized curve and final controller reconstruction. First produce a constraint
specification with frames, units, phase applicability, tolerances, source and
independent checker. Follow with model parity and original/converted-seed
residual tables. Only then test solver parameters on frozen versions.

Suggested study exercises: reconstruct a native Hermite trajectory and its
derivatives; reproduce official fixed-path TOPPRA; reproduce Drake shelf-motion
KTO and inter-knot collision checks; reproduce TrajOpt upright/pick-and-place
constraints and QP residual diagnostics. Apply each to one archived carry case
before expanding. Constraints at samples are not an all-time collision proof.
Ruckig provides jerk-limited generation, not environment collision planning or
automatic preservation of an existing obstacle-avoiding path.

## Pointers

- docs/status/OPTIMIZER_REVIEW_SUMMARY_20261202.md
- docs/agents/eng/2026-12-03_1112_optimizer-next-direction-review.md
- https://manipulation.csail.mit.edu/trajectories.html
- https://github.com/RussTedrake/manipulation/blob/master/book/trajectories/kinematic_trajectory_optimization.ipynb
- https://underactuated.mit.edu/trajopt.html
- https://web.stanford.edu/~boyd/cvxbook/
- https://github.com/NxRLab/ModernRobotics
- https://people.eecs.berkeley.edu/~pabbeel/papers/2014-IJRR-trajopt.pdf
- https://github.com/tesseract-robotics/trajopt
- https://github.com/tesseract-robotics/tesseract_ros2
- https://hungpham2511.github.io/toppra/quickstart.html
- https://github.com/hungpham2511/toppra
- https://github.com/pantor/ruckig
- https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html
