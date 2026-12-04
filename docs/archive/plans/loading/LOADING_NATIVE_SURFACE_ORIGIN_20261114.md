# Preserve native surface origins in placement consumers

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-NATIVE-SURFACE-ORIGIN
- owner: eng/codex/gpt-6
- generation: 1
- base_revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- depends_on: S2-SUPPORT-CONTACT-REVIEW
- scope: coordinate interpretation only; current contact-band/tilt limits unchanged

## Problem and result required

Typed surface publication carries native `origin_xy_container`; legacy adapter
retains `origin_local`. Consumers reconstructing `-nx*r/2` shift non-divisible
extent grids. Isolated native controls reproduce100% actual vs56.25% computed
support. Preserve actual origin throughout selected-target support and solver
edge/footprint checks and generated XY coordinates. XYZ volume's existing explicit
origin remains authoritative and unchanged. No hardcoded deployment offset.

Use a cohesive surface-grid helper shared by consumer modules. Native explicit
origin wins; preserve documented legacy behavior for old fixtures with no origin
without treating such a derived fallback as native producer metadata. Normal
typed O/G paths already provide origin; do not add a redundant per-site switch.
Keep resolution, native cells, hull, candidate order, band/tilt policy, UNKNOWN,
volume penetration, margins, sensors, Atlas model/scene identity unchanged.
Contact-model preference question is independent of this actual source defect.

## Acceptance and exact workload

Environment production/run.sh pinned ROS12-package install, no sim. Source tests
via test_source.py; installed via pytest --noconftest with imports verified in
install-production and fixture dirs only. One deterministic invocation per final
revision. Failures retain raw cases/logs, then repaired runs use fresh suffixes.

Matrix: native1cm/2cm; divisible/non-divisible physical XY extents; explicit
origin and legacy absent-origin fixture; headings0/90/180/270; aligned footprint,
subcell-shifted footprint and edge sliver. Require each declared combination >=1
sample. Correct selected-target support area agrees with hand-computable clipped
native-cell overlap (absolute area error<=1e-12m2, ratio<=1e-9); full-cell isolated
support should read1.0, not0.5625. Old generated coordinate/edge/volume discrepancy
must reproduce before code change. Explicit-origin coordinate-translation control
must give equivalent results; known occupied/unknown boundary slivers still
refuse via same-source volume. No footprint erosion, rounding or obstacle removal.

Use focused SelectedPose/PlacementQuery/solver-edge/request/runtime tests, and
original map replay. Capture source old/new origin, requested target, exact input
grids/results and params. Original run13 maps are diagnostic; do not require them
to pass the unchanged tilt policy. Label any changed reason and measure rather
than forcing original classification. Require0failures/0skips for declared matrix;
zero samples=not_evaluated. This AND is coordinate conformance, not task reliability.

Commands: `scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q`
with the focused matrix tests and existing test_selected_pose_admission.py,
test_selected_pose_diagnostics.py, test_placement_query.py,
test_placement_prior_requests.py, test_settled_admission_diagnostics.py.
Read-only original34lease replay to a fresh directory; all original raw hashes
must validate. Source and installed results must agree on actual source origin.

Build all12 with scripts/production/build.sh to fresh receipt; check_install pass;
installed focused behavior tests/import paths; git diff --check. Required source
hashes are frozen in build receipt with concurrent_changes[]. Commit only owned
files; do not discard foreign dirty deployment edits. Update closest normative
placement/native-grid documentation and focused tests in same commit.

## Evidence and limits

Evidence root docs/status/evidence/loading_tolerance_go/20261114/native_surface_origin/.
T1 each command/revision/dirty/source/import/time; T2 on failure exact finite input
grid, result/expected, traceback and stage, max8MiB per case and256MiB this unit.
Old run13 is referenced by hashes, not copied. Preserve all failed gates and
each exact before/after experiment source. Missing/invalid hashes make evidence
incomplete. No sim or scored quota needed; no current three-box success claim.

Output owned commit, role note and report. Next shared contact-rule integration
and a separately frozen full-model O job remain mandatory. G/O and active-view
qualification remain open; this subtask is not a substitute for them.
