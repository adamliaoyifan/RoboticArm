# 2026-11-14 -- Full-model O regression generation6 and support refusal replay

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-O-PROFILE-REGRESSION
- base_revision: 2b32db763c11de7d760867abe41ccc8bbd691c02
- started_at: 2026-11-14T02:11:01+08:00
- completed_at: n/a

## Summary

One frozen complete-model job finished two floor boxes and refused the third
before place descent. Offline retained-map replay identifies support_tilt_unsupported,
not a reported collision pair or changed nominal size. Original job remains failed.

## Requirement

Generation6 plan: exactly one current full-model floor/floor/stack witness with
actual terminal results, raw hashes, independent physics capture and clean teardown;
separate physical coverage and untriggered recovery qualification.

## Changed

No production source/config/perception/planning behavior changed. Added ignored
failure report, read-only replay script/output, audits and this role note.
Recorded user's deep-stacking/compactness question without changing policy.

## Verification

- Frozen `scripts/production/simulation.py --start --three-box --capture-physics`:
  INCOMPLETE,2 successful floor Actions,third CARRY_FAULT before index4 submission.
- Existing `audit_run.py`: hashes pass, complete functional contract false.
- Existing sampled containment/contact/cost helpers: scoped results in report;
  physics capture complete, third full released interval/model not_evaluated.
- `replay_settled_admission.py ... --output .../settled_admission_replay01`:
  exit0,34 leases/6 versions/12 predicted-actual comparisons; same size,
  final support73.11%, no unknown/penetrating columns, tilt proxy refuses.
- All2086 build source hashes unchanged; teardown0/residuals[]/no sim pidfile.

## Result

Blocked regression witness at current frozen revision, not parent-goal completion
or an external development blocker. Continue measured support-admission review,
explicit boundary diagnostics and subsequent frozen qualification. Do not tune
generic perception or widen thresholds from this simulation.

## Pointers

- docs/agents/discuss/2026-11-14_0210_loading-s2-o-profile-regression-g6.md
- docs/plans/LOADING_S2_O_PROFILE_REGRESSION_G6_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/O_PROFILE_REGRESSION_13_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/o_three_box_13/settled_admission_replay01/report.json
