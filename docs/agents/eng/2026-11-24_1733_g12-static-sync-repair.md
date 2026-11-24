# 2026-11-24 -- G12 bounded static scene startup repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G12-STATIC-SYNC
- base_revision: 7eea58c144cf14d96d11678fb1f996428256a777
- started_at: 2026-11-24T17:11:16+08:00
- completed_at: 2026-11-24T17:33:00+08:00

## Summary

Replace unbounded serial static sync with one bounded, verified transaction.
Historical specific stalled RPC remains unknown. Read-only startup warmup may
retry; unconfirmed writes cannot be resent. Keep single-flight lock and exact
existing geometry/ACM obligations. New isolated product and deployment freeze;
old failure and installation remain unchanged.

## Requirement

- Repair discovery/readiness and nested-budget mismatch; no generic retry.
- Fresh installed behavioural/native controls and rehearsal before reissue.
- Preserve four verdicts and gated single/original3/mixed/capacity continuation.

## Changed

- `src/luggage_planning/luggage_planning/motion/static_scene_sync.py`: owning30s transaction.
- `src/luggage_planning/luggage_planning/motion/planning_scene_client.py`: shared per-RPC deadline and timing/cleanup.
- `src/luggage_planning/scripts/scene_manager_node.py`: batched single-flight sync, sticky uncertainty.
- `src/luggage_gazebo/luggage_gazebo/operation_readiness.py` and driver:45s shared geometry/ACM gate.
- Nearby tests, planning README and architecture orchestration contract updated.

## Verification

- New `scripts/production/build.sh --evidence .../g12_static_sync_repair/20261124/build01`:15 packages, exit0,86.98s, no concurrent changes.
- New installed `check_install.py`:291/291; four asset links137 files; semantic consumer constructed offline.
- New installed `run_regression.py --output .../regression01`:455 exact IDs pass first attempt.
- Installed changed-scope59 and owner36 controls pass, zero source product imports.
- Fresh native ctest13/13; actual native owner42+5 RPCs pass.
- `native_static_controls.py --output .../native03`: six actual installed service controls pass, CDR retained; healthy/slow/no probe/late ACK/reject/wrong geometry.
- Production `rehearsal.py` exact argv in rehearsal_command.json: STARTUP_READY33.40s, score0, complete capture and zero residuals.
- Gate22 actual CLI controls pass; new release/frozen identity checks pass.
- Earlier harness/plugin/import-selection failures preserved, not substituted for product outcomes. Fresh static-linked observer build differs from old accumulated shared-library inventory; all current consumers tested, no binary-identity reuse. Separate determinism debt recorded.

## Result

- Runtime pass at `347f0f9b36148cf064228766fa66901204e1be78`; plan/freeze source at `b274e6a2d3c982891ceabfdf492291d51ad09eaf`.
- New freeze6971 files; product/P1/capacity remain not_evaluated.

## Pointers

- `docs/status/evidence/g12_static_sync_repair/20261124/REPORT.md`
- `docs/status/evidence/g12_static_sync_repair/20261124/engineering_verification.json`
- `docs/status/evidence/g12_static_sync_repair/20261124/fresh_build_inventory_delta.json`
- `docs/status/evidence/g12_static_sync_repair/20261124/FREEZE.json`
- `docs/agents/discuss/2026-11-24_1710_g12-static-sync-repair.md`
