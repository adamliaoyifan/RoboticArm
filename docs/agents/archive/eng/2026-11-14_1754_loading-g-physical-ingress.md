# 2026-11-14 -- G physical measured ingress

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-PHYSICAL-INGRESS
- base_revision: 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349
- started_at: 2026-11-14T17:56:09.026656+08:00
- completed_at: 2026-11-14T18:11:52.859116+08:00

## Summary

Connect standard physical observations to G owner transactions.

## Requirement

Preserve exact acquisition/source/modality/TF and calibrated terminal labels;
qualify source and installed behaviour before full-model integration.

## Changed

Added focused physical input preparation and ROS ingress; mapper node opt-in subscriptions/config provenance; aligned calibrated terminal labels through owner/kernel and fingerprint; focused tests and cargo_grid.md contract. No perception estimator, geometry margin, fusion threshold or coordinate rounding changes.

## Verification

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/run_tests.py source source04`: 122 tests +22 subtests pass, JUnit144 units, zero failures/errors/skips.

`scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build72`: exit0,6.884s,2142 source files stable.

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/run_tests.py installed installed01`: same122+22 pass. Seven runtime files byte-identical to source/install; real-node construction and acquisition TF exercised in isolated domain131; all test processes terminal. Failed attempts/CDRs/fixture copies retained. No simulator launched.

## Result

Pass at `65c9a31b3e45505345d0622670c91863c8931d3f` for finite physical ingress/source/install behaviour. G initialization, default full-model composition and three-box execution remain unqualified. Review inherited near-closed-face terminal semantics before declared-empty rollout; do not infer real sensor error or tune to simulator residuals. Parent goal remains open.

## Pointers

- docs/plans/LOADING_G_PHYSICAL_INGRESS_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/

- docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/REPORT.md
