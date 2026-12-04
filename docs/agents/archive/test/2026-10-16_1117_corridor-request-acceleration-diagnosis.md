# 2026-10-16 -- Corridor request fidelity and acceleration cause

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Completed the user's diagnostic objective: first added a staged-planning and
execution-checkpoint TODO to the existing corridor plan, then checked complete
request fields and reconstructed final spline accelerations from saved CDR.
No new Select/service/sim/execution calls; no product source or safety changes.

Both original/diagnostic request pairs differ only by the explicit leading source
waypoint (negative 12->13; positive 1->2). The runner prepends it and the backend
submits it. Both diagnostic arms' first requests have identical decoded fields.
Negative source and diagnostic responses nevertheless yield exactly identical
geometric and timed joint trajectories, excluding that added point as the cause
of this sample's acceleration failure.

Straight negative: J3 peaks at 0.3653185282641917 rad/s² against the inherited
0.3490658503988659 limit, +4.656%, at 1.185840409 s in zero-based interval 3->4.
All knot accelerations pass. All 13 bounded variants exceed J3; r0.040+v also
exceeds J2 and J4, with J4 largest at 0.564145979 rad/s². J6 does not exceed.

Cause: scalar joint-path trapezoid timing assigns knot derivatives using averaged
path tangents without constraining the final quintic extrema. Direction-changing
joint geometry plus those boundary derivatives yields inter-knot acceleration
excess. Independent coefficient solve, analytic extrema, SciPy BPoly and dense
sampling reproduce it. The offending interval contains no scalar profile phase
switch and no tiny duplicate-knot interval. A local constant-secant derivative
control with the same q endpoints/time passes; a whole-spline 3% time dilation
also passes acceleration for this sample, without solving its endpoint deficit.

Reconstructed 16 diagnostic plus 2 original responses; both positive saved
trajectory objects match reconstruction exactly. Source/install hashes match
and experimental runtime remains clean at 223d3a7a. Investigation complete;
formal P0/P2/P3 acceptance and runtime repairs remain separate unfinished work.

## Pointers

- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_request_acceleration/README.md`
- `docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_request_acceleration/analysis.json`
- `docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_request_acceleration/acceleration.png`
