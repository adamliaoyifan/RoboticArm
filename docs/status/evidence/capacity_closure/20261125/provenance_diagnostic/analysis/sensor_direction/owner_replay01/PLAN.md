# Actual O consumer replay of native sensor controls

Prospective diagnostic, 2026-11-26. Same Codex owns engineering/review/test under
user authorization. Base 6b7357a8; installed O libraries remain fa4842c9.
No product mutation, simulation, scoring or empty-space declaration.

Inputs: five projection_ab01 fixtures (plane, raised, old_plane, old_raised,
aligned_raised), nearest and interpolated modes, three archived frames each.
Each uses its own SDF pose, captured XYZ, manifest SHA and finite SDF oracle.
Additional analytic mode uses exact finite-plane/box intersections at the
declared ray directions; these are synthetic controls, never online evidence.
The active first_box_diagnostic geometry/config is loaded through the installed
configuration parser, including chamfer, absolute floor 0.53 and 0.02 resolution.
Fresh observed-only owner per fixture/mode. Three frames, no invented dwell.

Budget: 15 owners / 45 integrations, 120 seconds each, 1 GiB output total.
Compile and run the saved C++ consumer against installed O core/io; bind library,
header, executable and all input hashes. Export every known cell and every
surface column after each integration, receipts, source bottom-layer endpoints,
and elapsed times. Preserve errors with nonzero exit, never catch as pass.

Controls/interpretation:
- All 45 receipts must be INTEGRATED, observed revisions exactly 1,2,3.
- Analytic plane controls must have zero active occupied cells; finite floor
  is below the configured floor. A known free count >0 is required.
- Raised analytic controls require >=1 occupied active cell. Match all such
  cells in the paired sensor modes; a zero-sample fixture is not_evaluated.
- Plane sensor false occupancy count must be zero to pass this consumer gate;
  retain keys and surface heights otherwise. Report nearest and candidate
  separately; a relative improvement is not an absolute pass.
- Record unknown/free/occupied totals and bottom-layer hits. Do not infer
  readiness, placement admission, full-arm validity or capacity from counts.
  Those are not_evaluated in this experiment (no whole scene, self-mask or arm).
- Existing 20 um numerical failures remain failures; this experiment does not
  replace them or grant product adoption. Finite controls are not reliability.

Boundary dump: native XYZ+SDF -> exact binary double DTO/transform -> installed
ObservationStore -> complete cell/surface JSON. Window is all three frames;
capture complete iff all input hashes, 45 receipts and all per-frame outputs
exist. Reproduction: python3 ../run_owner_replay.py (fresh output directory only).
