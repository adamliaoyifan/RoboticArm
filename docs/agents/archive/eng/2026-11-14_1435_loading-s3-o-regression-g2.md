# 2026-11-14 -- full-model O connection-repair regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-O-REGRESSION
- base_revision: ac45f3b73a858d2ca534e21bda43edba3dd03275
- started_at: 2026-11-14T14:35:11+08:00
- completed_at: n/a

## Summary

Run frozen default O/full-model floor/floor/stack after finite connection repair qualification.

## Requirement

Generation2 plan LOADING_S3_O_REGRESSION_G2_20261114; three actual terminal successes, observed source continuity, physical floor/floor/stack, full static/model/payload/native gates, capture and teardown. Envelope coverage separate. No tuning/restart after first scored box.

## Changed

- No product changes during run; only evidence and read-only audit.

## Verification

- Production simulation.py o_connection_repair_23 using build66 terminated:3actions COMPLETE; independent physical gate fails box2/platform carry contact. Capture/source/teardown pass; no full physical qualification.
- Read-only next G source/init design written to docs/plans/LOADING_G_SENSOR_INIT_DESIGN_20261114.md; not dispatched and no product source edits during sim.

## Result

- Incomplete at frozen ac45f3b7:actual THREE_BOX_PASS functionally, physical gate fails due loaded box2/platform contact. Task stays open; no whole baseline/goal success.

## Pointers

- docs/plans/LOADING_S3_O_REGRESSION_G2_20261114.md
- docs/agents/discuss/2026-11-14_1434_loading-s3-o-regression-g2.md
- docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23/

## Post-run evidence

- `simulation.py ...o_connection_repair_23 ...build66... --start --three-box --capture-physics --capture-suction-inputs`:functional THREE_BOX_PASS,capture complete,teardown0/residuals[].
- `review_job.py ...o_connection_repair_23 --suffix 23`:INCOMPLETE;only no_recorded_forbidden_pairs gate fails.
- `review_repairs.py ... --output .../repair_audit23.json`:one actual full-original-scene suffix repair;source/model/endpoints retained.
- `replay_platform.py ... --output .../platform_replay24`:original17266carry samples pass;configured platform yields actual native payload/platform COLLISION4443.
- `replay_platform.py ... --output .../platform_full25 --all-legs`:original18720six-leg samples pass;platform catches initial conservative lift overlap29.874mm and actual carry collision. All native children exit0.
- Source2128files unchanged. Next:complete static environment + support-aware conservative departure design, no blanket ACM or perception tuning.
- docs/status/evidence/loading_tolerance_go/20261114/S3_O_CONNECTION_REPAIR_REGRESSION_REPORT.md

- Next design: docs/plans/LOADING_STATIC_PLATFORM_DEPARTURE_DESIGN_20261114.md; not yet dispatched, requires exact endpoint-support contract/positive native gate before implementation.
