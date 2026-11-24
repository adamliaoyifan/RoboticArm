# 2026-11-24 -- G12 atlas identity and activation repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PACKING-SEARCH-20261119
- subtask: G12-ATLAS-BINDING
- base_revision: 0ceb1216edaa10546d1db8e4b0ec5e498b753289
- started_at: 2026-11-24T19:32:54+08:00
- completed_at: n/a

## Summary

O2/O3 implemented at `9613f44cfecd553d4059b31398196695d71884fe` and verified at installed consumers. O4 stopped on its first same-scene native positive control (0.334s > original 0.2s budget). No comparison arms, new live release or scored cases. Task remains blocked at that prerequisite; historical verdicts preserved.

## Requirement

Follow `cb712c093ba6643cf67586fa864b9398780e4c30` O2–O5. Preserve raw execution certification, source atlas qualification and all existing safety/search policies. Distinguish portable reuse from actual activation and current carrying feasibility.

## Changed

- Resource-content-bound `luggage_description.atlas_model_identity`; explicit source-preserving v2 qualification migration.
- Shared real loader preflight and post-wiring read-only status, explicit required/optional/disabled mode, required driver readiness gate.
- C/A boundary tests, actual native activation test, closest package/artifact/production documentation and install inventory.
- Isolated worktree/prefix `/home/adamliao/.cache/elfin-g12-atlas-binding`; source commits fast-forwarded into the primary branch, unrelated dirty files preserved.

## Verification

- `scripts/production/build.py --evidence <evidence>/build02`: 15 packages, exit 0, concurrent changes zero.
- Isolated `scripts/production/run.sh python3 scripts/production/check_install.py --output <evidence>/install02.json`: 296/296.
- `run_installed_controls.py` affected scope: 185 passed, zero source product imports. Original regression: 459 passing IDs, old455+declared4 independently rejudged without rerun; old aggregator false remains.
- Installed native atlas fixture: 25 passed after one documented test-only Humble API correction; synthetic robot scope explicitly retained.
- `real_identity_controls.py`: 24 real S20 C1–C13 variants passed. C14 exercised through the installed certification boundary regression.
- `installed_consumer_probe.py`: installed launch/actual prepare standard parameter RPC active, reader/router/hints identical, status write rejected. `installed_mode_controls.py`: A2–A5 actual entry/owner behavior; A6 real boundary injection plus installed driver negatives, zero Prepare calls.
- `carry_replay_inputs.py`: 384 archived router target/seed matches <1e-12; `carry_seed_inventory.py`: 192 extra atlas seeds offered, zero native calls.
- `run_carry_replay_attempt01.py`: one same-scene native positive-control RPC failed DEADLINE_OR_CHECK_CAP; stopped before both arms and negative controls. Exact request/response and owned teardown retained. Current script native entry disabled; dry-run maps 576 tags.
- Shared assets: four links, 137 content-verified files. Old analysis and bound report SHA unchanged. Failed engineering attempts disclosed in REPORT.md.

## Result

Blocked beyond the passed O2/O3 scope: O4 positive control did not complete, O5 not ready. No budget adjustment, native retry, search tuning, Gazebo or scored product run. Next prerequisite is native stage timing and a revised bounded control plan; do not reuse an old release for new bytes.

## Pointers

- `docs/agents/discuss/2026-11-24_1932_g12-atlas-binding-repair.md`
- `docs/status/evidence/g12_atlas_binding_review/20261124/PLAN.md`
- `docs/status/evidence/g12_atlas_binding_repair/20261124/REPORT.md`
- `docs/status/evidence/g12_atlas_binding_repair/20261124/engineering_verification.json`
- `98ada913`
- `9613f44cfecd553d4059b31398196695d71884fe`
