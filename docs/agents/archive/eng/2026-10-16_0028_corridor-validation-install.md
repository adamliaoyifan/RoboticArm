# 2026-10-16 -- Corridor validation and isolated installation

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Progress commit `041486811ce1c84a14025e20d0932321dc268da2` on the independent
branch adds final spline validation and offline ROS message checks. Resolved
limits are mandatory inputs. Quintic position, velocity and acceleration
extrema are checked between knots. Native validation responses must match
request, scene, model and sample count; missing clearance fails closed.
Distances are requested at every sample. No live service has been called.

The independent `build-corridor` and `install-corridor` now build nine packages.
55 behavior tests pass using the installed modules, and real GetCartesianPath
and ValidateRouteV2 messages round-trip through CDR while preserving scene and
attachment fields. Four new runtime files match source/install hashes; the
worktree was clean when the manifest was generated. No master edits or changes
to another agent's installation were made.

Initial explicit-package build omitted `elfin_control`; corrected command uses
`--packages-up-to luggage_planning st09_contracts`. Initial ROS-environment test
collection imported unrelated tests via launch_testing; the pure test command
now explicitly disables plugin autoload. Failed collection XML is retained in
`validation_install`, passing outputs in `validation_install02`.

The message check observed decoded scene equality but differing reserialized
CDR bytes. Raw captured-byte identity must not be confused with repeated-message
serialization identity. Integration must bind the captured bytes and separately
verify scene fields rather than recomputing an unstable byte hash per guard.

Not complete: native service transport wiring, adaptive collision interval
validation beyond the production 10 ms sample grid, opt-in graph integration,
baseline regression, and exact historical fixture joins. The current checker
reports sampled clearance, not a continuous clearance proof. P1 remains partial;
P2/P3 remain not_evaluated. No MoveIt, Gazebo or Isaac process was launched.

## Pointers

- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/status/evidence/bounded_cartesian/g1/validation_install02/p1_behavior.xml`
- `docs/status/evidence/bounded_cartesian/g1/validation_install02/ros_messages.json`
- `docs/status/evidence/bounded_cartesian/g1/validation_install02/install_manifest.json`
- `041486811ce1c84a14025e20d0932321dc268da2`
