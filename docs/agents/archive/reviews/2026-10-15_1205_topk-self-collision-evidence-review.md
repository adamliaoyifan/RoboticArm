# 2026-10-15 -- Top-K self-collision evidence review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only review of the reported research run at ab05be1. No simulation,
training, product changes, or task lifecycle changes were performed. Current
research HEAD is dbc24a3 and its worktree was clean when inspected.

The manifest reports F0-F8 pass, capture_complete=true and replay_possible=true.
An independent SHA256 check of its 53 listed files found 52 matches and one
mismatch: PROGRESS.md. The README explicitly says that document was updated
outside the run. Preserve the run manifest and its original document if
available; otherwise record the post-run mutation explicitly and generate a
separate current archive manifest. Do not claim the present archive matches
every hash in the run manifest.

The two rollout reports corroborate maximum tracking errors of 0.0060833 rad
and 0.0097491 rad and 1738 sampled self-contact checks with zero hits each.
Both reports explicitly set payload_weight_compensation=on. These results
support the declared compensated teacher-replay foundation experiment, not
physical payload capacity or learned planning success. Sampled zero contacts
does not establish continuous positive clearance of the executed trajectory.

The README records original-route negative controls and a replanned RETURN;
the production SRDF remains unchanged. Product certifier self-collision
exclusions therefore require separate review before its labels are accepted
as research teacher positives. Learned valid@K remains zero. The reported
sub-millimetre planned clearance and measured joint tracking error have not
been combined into a Cartesian clearance guarantee. No clearance threshold
is approved by this review.

commands.sh regenerates the pristine upstream test baseline from the pinned
commit. It still depends on pre-existing asset caches, decoded teacher bundles
and an existing dataset when present; a clean Git revision alone does not
establish rebuild-from-empty reproducibility. The script overwrites several
evidence paths, and the README says the prior fast-return reports were
overwritten. Future diagnostic runs should use unique TOPK_EVIDENCE paths
and preserve failure artifacts. This review did not rerun tests or independently
recompute the 260 validation outcomes.

Recommended next bounded research milestone: establish multiple robot-valid
teacher routes under the enforced collision policy, fix exact start/goal
conditioning, and measure held-out valid@K against retrieval using the same
validator. Defer model scaling until it produces valid robot candidates.

## Pointers

- docs/status/evidence/step_topk/2026-10-15_self_collision/README.md
- docs/status/evidence/step_topk/2026-10-15_self_collision/manifest.json
- docs/status/evidence/step_topk/2026-10-15_self_collision/demo/mujoco/rollout_mujoco.json
- docs/status/evidence/step_topk/2026-10-15_self_collision/demo/isaaclab/rollout_isaaclab.json
- research/step-bpp-topk/scripts/topk/commands.sh
- research/step-bpp-topk/docs/topk/NEXT_REQUIREMENTS.md
- docs/agents/eng/2026-10-15_1152_step-topk-self-collision-done.md
