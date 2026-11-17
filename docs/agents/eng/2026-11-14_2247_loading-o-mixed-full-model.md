# 2026-11-14 — Mixed O full model

- historical_status: blocked
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-O-MIXED-FULL-MODEL
- base_revision: b88ea606661d875431396a69c38ba46b7583f300
- started_at: 2026-11-14T22:47:50+08:00
- completed_at: n/a
## Summary

Frozen mixed RGB-D/Livox full S20 O run completed all three boxes, including
stacking. Functional audit passed; mixed-sensor acceptance remains incomplete.

## Requirement

Allfunctional/contact/stack/capturegatesandpositivebothsensorreceipts;noagechange.

## Changed

Evidenceonly,productb88ea606/build86.

## Verification

production/run.sh /usr/bin/python3 scripts/production/simulation.py with
--occupancy-backend observer --observation-sources rgbd_lidar --start --three-box
--capture-physics --capture-suction-inputs. Execution finished; exact plan and
root manifest retained. No product changes were made during the run.

## Result

At the progress review on 2026-11-14, all three operations reached COMPLETE.
The independent functional audit passed all 15 recorded gates, with actual
stacking, complete capture, no recorded forbidden contact pairs, qualified
Atlas identity, and clean teardown. Sampled payload enclosure passed for all
three boxes. These finite observations do not establish continuous collision
coverage, real perception accuracy, reliability, or an efficiency improvement.

Mixed input acceptance is not_evaluated: the retained final window contains
33 positive RGB-D integrations, 127 raw Livox clouds and 69 unmasked LiDAR
clouds, but no masked LiDAR clouds or Livox integration receipts. The remaining
failure boundary is between unmasked input and self-mask output; its cause is
not yet established. This window does not prove that LiDAR was absent during
the whole operation. Preserve the failed result before any further run.

The separate departure audit is incomplete. Its response association assumes
request IDs are unique, while candidate attempts reuse an ID. Association by
route and scene digests needs independent rechecking; do not interpret this
auditor failure as a demonstrated motion collision or waive it as passed.

Parent remains active. Next: localize missing LiDAR self-mask output and finish
the departure evidence audit before qualifying mixed-sensor closure.

## Pointers

- docs/plans/LOADING_O_MIXED_FULL_MODEL_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_01/
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_01/acceptancem01.json
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_01/mixed_input_audit/result.json
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_01/departure_audit_m01.json

## Follow-up audit

Full request/route/scene binding resolves six unique certificate exchanges; the
corrected departure audit passes with five accepted certificates, no errors,
and four binding tests pass. Original failed audit remains. Necessary-chain TF
replay finds 69/69 LiDAR arrivals unavailable in bag order, 68/69 available after
subsequent TF. This is a timing hypothesis, not callback-order proof. Actual
self-mask statuses were not captured. Component mixed acceptance remains
incomplete; instrumentation is required before another run. See REPORT.md.
