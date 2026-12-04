# 2026-11-14 -- Explicit simulated depth dropout fixture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-DROPOUT-FIXTURE
- base_revision: a51115650bd543263e47bc79391234c29f19e5b1
- started_at: 2026-11-14T05:20:44+08:00
- completed_at: 2026-11-14T05:34:25.621036+08:00

## Summary

Preparing a default-off Gazebo sensor fault workload for actual pre-pick view recovery. No generic perception, placement policy, or collision tolerance changes.

## Requirement

Implement the finite conformance matrix in the dispatched plan, preserving exact selected pre/post-injection depth and model-bound configuration. Actual triggered full-model recovery is a separate frozen integration gate.

## Changed

- Gazebo-only pure fault model, ROS exact-TF port and bounded evidence owner; explicit runner freeze/binding/audit, finite diagnostic deadline and focused behavioral tests.
- Closest production README and installation checker updated.

## Verification

- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/view_dropout_fixture/gate.py source source02`:167pass,0fail/skip.
- Same gate `installed installed02`:167pass,0fail/skip,actual installed script/module origins verified.
- Build42:12packages,unchanged source hashes;install checker237pass.
- Actual consumed run15 global48/8px replay reproduces measured region-only suction domain and production observation need;raw03pass.
- Raw01/raw02 harness JSON serialization failures preserved,no product changes to satisfy replay.
- `git diff --check`:pass;global agent contract192existing issues,no new own-note issues.

## Result

- pass at `4f814e1daf9b0611a982f9c660fe4f9b48af968d`;finite implementation conformance only. Actual view Action/reobservation/resume remains open. No performance or hardware qualification claim.

## Pointers

- `docs/plans/LOADING_S2_VIEW_DROPOUT_FIXTURE_20261114.md`
- `docs/agents/discuss/2026-11-14_0516_loading-s2-view-dropout-fixture.md`

- `docs/status/evidence/loading_tolerance_go/20261114/VIEW_DROPOUT_FIXTURE_REPORT.md`
