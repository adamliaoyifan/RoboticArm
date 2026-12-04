# Bounded selected-placement admission diagnostics, behavior unchanged

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-PLACEMENT-ADMISSION-DIAGNOSTICS
- owner: eng/codex/gpt-6
- base_revision: 2b32db763c11de7d760867abe41ccc8bbd691c02
- generation: 1
- input_evidence: O_PROFILE_REGRESSION_13_REPORT.md and original retained leases

## Scope and implementation

Keep every current selected-target acceptance decision and threshold. Add opt-in
diagnostics through the same predicate, not a second algorithm: concrete refusal,
native resolution, requested container-absolute bottom/centre, nominal size,
support ratio/minimum, height span/tilt limit, and column counts as reached.
Keep the existing bool-returning requests API compatible. Runtime records one
bounded JSON per settled-target check, bound to actual last-map epoch/revision/
observation and geometry identity. No arrays, point clouds or giant histograms in
this record; original snapshot pages already supply replay detail. Released
target equality remains the current policy and gets an explicit verdict.

Do not modify perception, placement order, support criteria, motion execution,
map/source freshness, margins or exceptions to collision policy. No live simulation
required; this unit does not qualify the failing physical layout or three-box job.

## Acceptance, workload and exact procedure

Environment: production/run.sh pinned ROS/native12-package install, source override
only through test_source.py; no sim. One deterministic invocation per final source
revision (repair failing fixtures only with preserved logs, new evidence suffix).
Candidate matrix at native1cm/2cm: flat supported target; lower ledge in old5cm
band; ramp; deficient support; unknown support; occupied overlap; hull violation;
unknown/occupied XYZ volume; finite quarter turns and nonhorizontal request.
For each constructed case require >=1 exercised sample, explain.reason exactly
matches the original callable, and unchanged expected acceptance. No changed
numerical policies. This AND is API/diagnostic conformance, not per-box reliability.
Missing case samples = not_evaluated, not pass.

Focused tests via:
`scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q`
with test_selected_pose_admission.py, new test_selected_pose_diagnostics.py,
test_placement_prior_requests.py and new runtime diagnostic test. Require0 failures
and0 skips for this declared matrix; existing assertions for tiny dimensions,
unknown, occupied, support and directed pose continue passing. A recorder failure
must propagate and cannot turn a refusal into an allowed motion. Runtime tests
must show exact actual source/size/target and no actuator/map write call.

Read-only replay of original run13: reconstruct34 same-lease maps/6 unique content
versions, predicted+actual gives12 verdicts. Compare each diagnostic-enabled
verdict and critical metrics with preserved settled_admission_replay01/report.json;
accepted at216, support_tilt_unsupported at281/284/290/292/297. No extra synthetic
observations or GT. Source and installed runs must both match all12, and original
CDR hashes must all validate. Do not overwrite the original replay report/script.

Final production build all12 packages with scripts/production/build.sh and fresh
evidence directory, check_install.py pass, installed targeted tests with product
imports proven installed (test fixture paths only), git diff --check pass. Freeze
commit/build/source hashes and archive the actual command/log/environment/revision.

## Dump and failure procedure

Evidence root docs/status/evidence/loading_tolerance_go/20261114/support_diagnostics/.
T1 command/revision/source/imports/log per case; T2 failed assertion traceback,
candidate/map input or exact original CDR pointers and reason/metrics, max256MiB
this unit (run13 originals referenced without duplication). Retain each failed
gate before repair. No sim/global process/unknown workaround. Finish with role
note, owned commit, report and lifecycle result; support-rule redesign remains
separate and requires an explicit semantics/test matrix.
