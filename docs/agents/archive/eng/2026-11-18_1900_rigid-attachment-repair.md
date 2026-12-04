# 2026-11-18 -- Rigid attachment repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: RIGID-ATTACHMENT-REPAIR
- base_revision: b5c95a8cb1fff2ed5998815a0afc8b402be33068
- started_at: 2026-11-18T18:34:16+08:00
- completed_at: 2026-11-18T19:00:00+08:00

## Summary

Single native injection plus entity-bound reconciliation; unknown outcomes stay
owned and fail closed. Product integration acceptance remains pending.

## Requirement

- Implement the frozen repair plan without retrying ambiguous mutations, changing
  geometry/safety thresholds or reinterpreting GEN3's failed campaign.

## Changed

- `src/luggage_gazebo/luggage_gazebo/rigid_attachment.py`: durable reservation,
  captured native invocation, shared deadlines and sticky unknown ownership.
- `src/luggage_gazebo/src/rigid_attachment_probe.cpp`: typed native transport,
  exact entity/joint reconciliation, one mutation, retained snapshots/timing.
- Spawner carry/release/clear/finalize boundaries and launch capture wiring.
- Colcon installation, installed binary provenance checks, behavioural controls,
  package README and existing regression-closure skill.

## Verification

- `scripts/production/build.sh --evidence docs/status/evidence/rigid_attachment_repair/20261118/build04`: exit0; source drift zero.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/rigid_attachment_repair/20261118/checks/install_final.json`: 264/264.
- `python3 docs/status/evidence/rigid_attachment_repair/20261118/checks/run_cp2.py`: 515 exact parent identities, 0 fail/error/skip, 153 subtests pass.
- `scripts/production/run.sh python3 docs/status/evidence/rigid_attachment_repair/20261118/native04/run_controls.py`: two distinct real Fortress callback/replacement cases pass, one injection per box, physical follow/detach confirmed, unchanged hashes, owned teardown.
- Native02 absent endpoint refuses carry and preserves unknown. Native01 proxy
  and native03 fixture failures remain archived with diagnosis; no scored O run.
- Skill quick validation and scoped whitespace checks pass. Full O/RGB-D,
  real-cell release/support and population reliability are not_evaluated.

## Result

- Scoped repair passes at `9e8781fa8135c5cee05e37a3b5c8a304606cec70`. Historical RPC nondelivery/queue/reply-loss
  remains unresolved without old server traces. Dispatch a fresh frozen GEN4 to
  Claude read-only; no retry of GEN3.

## Pointers

- `docs/plans/RIGID_ATTACHMENT_REPAIR_20261118.md`
- `docs/status/evidence/rigid_attachment_repair/20261118/REPORT.md`
- `docs/status/evidence/rigid_attachment_repair/20261118/verification.json`
- `docs/agents/discuss/2026-11-18_1834_rigid-attachment-repair.md`
