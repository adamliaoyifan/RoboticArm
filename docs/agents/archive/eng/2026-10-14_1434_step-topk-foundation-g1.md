# 2026-10-14 -- STEP-TOPK FOUNDATION G1 (dual-sim Top-K research scaffold)

- role: eng
- agent: cursor
- model: claude-opus-5.5
- cli: cursor
- status: done
- parent: STEP-TOPK-20261014
- subtask: FOUNDATION
- base_revision: 6f362a4e11877555ec923151638aec60eb091ac1
- started_at: 2026-10-14T12:14:35+08:00
- completed_at: 2026-10-14T14:35:00+08:00

## Summary

FOUNDATION G1 passes F0-F8 as a scaffold AND (each mandated unit passed once,
no reliability claim). The external research repo `research/step-bpp-topk`
(branch `research/dual-sim-topk-g1`) was forked from upstream STEP-BPP `6f362a4`.
It holds:
- shared contracts, and Elfin `56b2a41` assets converted for MuJoCo and Isaac Lab;
- the two physics backends, the upstream EMS placement adapter, and the G2 teacher import;
- a trajectory layer: phase slots, a CVAE Top-K model, retrieval and RRT-Connect
  teachers, and one shared repair/retime/validate/release-target pipeline;
- train/resume/infer/evaluate entry points, plus a per-backend demo with a
  labelled `teacher_replay`.

Learned success is zero and is reported as zero: held-out analytic valid@K is 0
at K=1/4/8, and the robot-canonical request is refused as `no_validated_candidate`.

## Requirement

- Interpretation: `docs/plans/learned_placement_research/05_step_bpp_dual_sim_topk_master_plan.md`
  sections 6-9, gates F0-F8, research-only. No production ROS motion, master
  merge, long training, or push.
- A missing engine or teacher counts as `not_evaluated`, never a pass. A
  `pass` close is allowed only when every gate passes from a clean research commit.

## Changed

- Research repo commits `59624ef`, `3d57295`, `6a9a8bb`, `92b8756`, `16375eb`. Contents:
  `topk/{contracts,assets,backends,placement,teacher,model,validate}`,
  `scripts/topk/*` (including `commands.sh`), `cfg/topk/*`, `tests/topk/*` and
  `docs/topk/{UPSTREAM_AUDIT,LICENSES,NEXT_REQUIREMENTS}.md`.
- Elfin workspace: this note, and the generation-2 thread Result. No product code changed.

## Verification

- `scripts/topk/commands.sh` at `16375eb` (dirty 0): exit 0, about 150 s.
- `pytest tests/topk`: 43 passed.
- Upstream tests: the same 4 collection errors as the pristine baseline (no new failures).
- Backend smokes, F2-F4: MuJoCo and Isaac pass.
- F5 (200 updates, CPU): fixed-batch reconstruction loss falls 97%, reload difference 0.
  The 10-update resume restored the optimizer, and the step went 200 to 210.
- F6: all 4 negative controls are refused (NaN, joint limit, inserted obstacle,
  shifted target). The positive teacher replay is valid. `validate_replay.py`
  reproduced all 260 candidate rows.
- F7: on both backends the trace is joined and the model decision is a named
  refusal. The teacher replay passed release, retreat and return, resting
  0.6 mm (MuJoCo) and 0.4 mm (Isaac) xy from the target.
- `write_manifest.py`: F0-F8 pass. Capture complete, replay possible, 25 MiB.

## Result

- pass at research commit `16375ebc72deb7353b1fa212652d6608f7205201`; mailbox Result revision is the unchanged Elfin workspace `a920f4bd0a1549447da059c5a62461d05095b35c` (the mailbox only resolves Elfin commits).
- Declared deviations:
  - Isaac used the existing `env_isaacsim` (Isaac Sim 5.1.0, Isaac Lab 0.53.0)
    read-only via `PYTHONPATH`, not a cloned environment.
  - F7 rollouts use `--payload-weight-compensation on`. The attached payload's
    weight is cancelled in the same way robot link weight already is. The
    reason: with 8 kg, joint 5 needs 48.6 N*m static against a 34 N*m URDF
    effort, on 22% of carry samples. The uncompensated failure is preserved in
    `demo/mujoco_payload_weight_uncompensated_fail/`.
  - Torque-aware validation is the top open requirement.
- Other limits:
  - the classical RRT-Connect teacher reaches `search_timeout` at 60 s;
  - only 1 positive robot teacher route exists;
  - the 48-slot layout cuts teacher clearance by 0.6 mm.
  All are in `NEXT_REQUIREMENTS.md`.

## Pointers

- `docs/agents/discuss/2026-10-14_1214_step-topk-foundation-g1-gen2.md`
- `docs/status/evidence/step_topk/2026-10-14_foundation_g1/manifest.json`
- `docs/status/evidence/step_topk/2026-10-14_foundation_g1/commands.sh`
- `research/step-bpp-topk/docs/topk/NEXT_REQUIREMENTS.md` (research repo `16375eb`)
