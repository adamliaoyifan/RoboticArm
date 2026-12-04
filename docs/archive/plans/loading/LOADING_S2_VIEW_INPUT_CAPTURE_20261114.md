# Exact consumed suction-input diagnostic option

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-INPUT-CAPTURE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: a07631484813ed2ee401b745025eadcebfa5f231
- depends_on: S2-VIEW-CYCLE-INTEGRATION

## Scope

Raw replay found selected TF is8ms beyond historical archive. Expose existing
SuctionInputCapture through an explicit --capture-suction-inputs simulation-runner
option. Enabled capture is bound to this run's directory; do not modify component,
top, quality, contact, TF, motion, placement or hardware behavior. No new required
observation. Absence preserves existing launch wiring. This diagnostic is not a
new production perception path.

Audit enabled selected acquisitions against exact identity/generation/stamp
captured cases, record hashes/byte counts and depth-array parity with the original
selected CDR. A missing/wrong identity/stamp/changed depth is incomplete evidence,
not a task feasibility refusal. No selected acquisition means not_evaluated;
startup-only and pre-acquisition failure cannot claim measured inputs. Preserve
original errors and captures. Audit exceptions must not prevent owned teardown.

## Decision-complete acceptance

Finite AND conformance, not per-unit probability. One sample per required branch;
zero=not_evaluated. Tests: disabled leaves supplied environment unchanged;
enabled overrides only diagnostic root and actual child process receives that
path; actual SuctionInputCapture stage/pin data match selected CDR and audit
reports complete; wrong stamp,wrong instance,wrong generation,changed depth,
missing input and corrupt bytes refuse completeness with explicit causes;
no selected acquisitions is not_evaluated; missing evidence invalidates aggregate
capture result without hiding a successful operation result; audit exception
does not skip teardown (existing runner finally ownership retained).

Run new behavioral tests plus existing simulation, suction-input replay,
acquisition capture and driver recovery regression through production/run.sh
/usr/bin/python3 scripts/production/test_source.py <exact paths>. Require0unexpected
failure/skip; preserve JUnit/logs, command, revision/dirty and relevant source bytes
in each numbered gate. No broad source test required for a scripts-only change;
installed evaluator/capture replay must use install-production imports and pass.
No full-model qualification in this unit. Next actual model run must enable the
flag and produce selected exact inputs before the21case raw replay is resumed.

## Capture and revision rules

Diagnostic selected input capture retains existing4identities x4selected cases,
8MiB/case and8frame staging bounds. Maximum128MiB retained cases plus bounded
selection events; capture is optional and includes overhead, no performance claim.
Whole finite test gate256MiB; archive failures before fresh runs. Required T1/T2:
selected CDR/input NPZ/JSON/identity/hashes/reason at the failed case boundary;
whole case with exact runner command, source/dirty/import paths and JUnit. Never
overwrite an evidence directory. Product files frozen during each finite gate.
Commit only owned scripts/tests/nearest docs. Preserve foreign dirty files.
