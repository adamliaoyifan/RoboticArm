# 2026-11-22 -- P1-P3 source-owned observation and priors

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: P1-P3-20261122
- subtask: IMPLEMENT-INTEGRATE
- base_revision: 185c32afeacea6a628079bc6050fe31d1947b854
- started_at: 2026-11-22T17:16:04+08:00
- completed_at: 2026-11-22T18:46:14.749820+08:00

## Summary

Implemented P1 targeted pre-pick observation, P2 verified-region authority and P3 immutable structural evidence at their owning boundaries. Engineering and installed integration controls pass. Deployment/full-cycle/capacity remain not_evaluated; existing scored verdicts are unchanged.

## Requirement

- Complete the approved P1-P3 plan with source-owned evidence, one collision/placement map, bounded recovery and focused maintainable modules. Preserve unknown, safety thresholds and unrelated working-tree changes.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation/container_observation.py`: qualified needs and task allowance; simulation adapter reuses guarded motion and fresh observations.
- `src/uld_occ_observer/src/verified_empty_store.cpp`: partial owner authority, invalidation, identity, journal and restart behavior.
- `src/luggage_description/luggage_description/container_structure.py`: deployment schema and conservative one-time projection; O readers preserve provenance and support semantics.
- `docs/architecture/observation_priors.md`: ownership, activation, compatibility and limits; README and height-consumer table aligned.

## Verification

- `bash docs/status/evidence/p1_p3_implementation/20261122/verify_installed_final.sh`: 453 passed, 1 explicit historical fixture exclusion, no skips; installed imports only.
- `ELFIN_CONTROL_RUN_RECORD=docs/status/evidence/p1_p3_implementation/20261122/installed_probe.json scripts/production/run.sh python3 docs/status/evidence/p1_p3_implementation/20261122/run_installed_controls.py src/luggage_packing/test/test_unknown_blocker_probe.py --junitxml=docs/status/evidence/p1_p3_implementation/20261122/installed_probe.xml`: 2 passed.
- `scripts/production/build.sh --evidence docs/status/evidence/p1_p3_implementation/20261122/production_build07`: 15 packages pass, no concurrent changes, 906 installed Python syntax checks.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/p1_p3_implementation/20261122/install_check03.json`: 291/291 pass.
- Native CTest 13-suite baseline passed; all five suites affected by the later journal change have passing latest outcomes. Exact split and preserved fixture failure are in REPORT.md.
- Installed native O service control: apply/read/revoke, 10 main RPCs, journal identity proof, owner exit 0. No Gazebo/controller or scored run.

## Result

- pass at `3aa606dc696d875cc4fd48d4b0bd898ff9da120b` for the engineering/offline integration scope. Real geometry/survey and a new frozen live contract remain prerequisites for effectiveness claims. Tested working-tree identity includes disclosed pre-existing changes, not committed by this task.

## Pointers

- `docs/status/evidence/p1_p3_implementation/20261122/REPORT.md`
- `docs/status/evidence/p1_p3_implementation/20261122/summary.json`
- `docs/agents/discuss/2026-11-22_1715_p1-p3-implementation.md`
- `docs/agents/reviews/2026-11-22_1715_p1-p3-implementation-plan.md`
