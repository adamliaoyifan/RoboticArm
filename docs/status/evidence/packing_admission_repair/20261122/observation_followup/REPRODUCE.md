# Reproduction and evidence limits

The original `engineering/` bundle stays immutable. Start by running its
`seal_evidence.py --verify`; verify the external input manifest before any
geometry replay. This follow-up binds the same G11 snapshot, calibrated
transforms, actual source clouds and robot model; never substitute the current
default world/base transform or read simulator entity truth.

Exact invocation, exit, streams, program objects and resource observations are
under `commands/*/result.json` and `program_inputs.json`. Failed code versions
remain in `program_objects/`. The original NumPy-summary failure is retained;
`recover_cohort_summary.py` reconstructs the summary only from complete JSONL.
The result does not retroactively change that process exit.

Do not rerun a script into this sealed folder. For static reproduction, make a
separate sibling working copy under the same date parent so the scripts' frozen
`../engineering/` inputs remain valid. Give every command a fresh `--name` and,
for the native comparison, a fresh `--output` subdirectory. Never refresh the
original manifest to make changed data appear authentic. Scripts are not
automatic authorization to renew a consumed planning or acquisition budget.

The static analysis chain is:

1. `analyze_observed_rays.py`: source identity and snapshot cutoffs, receipt/cloud
   pairing and continuous segment/hull/enclosure geometry. Current version fixes
   the old NumPy JSON serialization failure; raw historical execution remains.
2. `join_historical_hits.py`: validate the preserved endpoint witnesses against
   strictly pre-snapshot receipts, not merely an unchanged map revision.
3. `trace_unknown_segments.py`, `project_unknown_camera.py`,
   `trace_foreground_and_mask.py`: distinguish prefix coverage, true CameraInfo
   projection, actual selfmask subset and nearer measured returns. Infinite
   directions diagnose occlusion only, never imply measured free space.
4. `attribute_foreground_robot.py`, `trace_robot_visibility.py`,
   `trace_static_foreground.py`: compare the robot's identity-bound collision
   geometry and public planning priors; compose object and local poses fully.
5. `compare_ik_visibility.py`: exactly the eight frozen seed cells, no motions.
   `compare_guarded_routes.py`: separately bounded four-request private-scene
   native plan test; no simulator or actions. Preserve healthy and collision
   negative controls before interpreting the two routes.

`finalize_followup.py` verifies the installed code, current build/test/install
artifacts and implemented-hint equivalence to the guarded witness, then writes
the scoped machine decision. Native implementation, solver or robot geometry
identity changes invalidate reuse. A later run must create new evidence and
cannot label itself the historical experiment.

The final installed test argv is in
`commands/seed_installed_regression01/result.json`: four focused startup/driver
test files, with the existing planning-test helper path. It produced111 passes.
These finite deterministic controls are not a population reliability test.
Product success, continuous-space completeness, physical floor/bump origin and
capacity remain outside what these artifacts prove.
