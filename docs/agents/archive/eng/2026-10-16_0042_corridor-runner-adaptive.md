# 2026-10-16 -- Corridor runner and collision interval bounds

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Commit `498909af` in the independent branch assembles the bounded planner,
GetCartesianPath transport, legacy retimer and native final-path validator.
The runner builds FK from the provided exact world-root URDF and hashes the
URDF+SRDF strings using the native validator's convention. It rejects non-world
roots instead of silently applying a different model transform. Scene guards
include fixed-frame transforms, collision geometry, attachment and ACM.

Collision interval refinement derives link bounding spheres from URDF collision
geometry (including actual scaled mesh vertices), extends them with the attached
payload and sums downstream origin lengths for revolute-joint point-motion
bounds. Twice the point-speed sum bounds relative self-collision motion. The
global analytic final-spline velocity extrema determine how much clearance may
close between adjacent native samples. Insufficient margin triggers denser
samples; exhausted rounds/sample caps return collision_interval_unresolved,
not a pass. The bound is intentionally conservative and not performance-tested.

76 offline behavioral tests passed; nine-package independent build and ROS
message round-trip checks passed. An initial refinement test exposed floating
timestamp spacing above the requested interval by about 6e-8 ns; refined stamps
are now rounded to integer nanoseconds and positions evaluated at those same
times. These tests are not live MoveIt or fixture recovery evidence.

Still needed: executable capture/replay harness and resolved-policy export,
actual runner construction/native-service checks, six exact historical fixture
joins, regression comparison, production factory opt-in wiring and the bounded
P2/P3 campaigns. No external service, Gazebo or Isaac was started. Goal remains
active; no feasibility/speedup claim and no P2/P3 pass.

## Pointers

- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/status/evidence/bounded_cartesian/g1/adaptive_runner02/`
- `498909af`
