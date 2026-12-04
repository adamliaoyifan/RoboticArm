# 2026-10-13 -- BASELINE G1 execution plan

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- base_revision: b1de4cb9f9ea17e4b3aae277a4306574284ca812
- started_at: 2026-10-13T16:45:15+08:00
- completed_at: n/a

## Summary

Q-20261013-1 claimed at generation 1. This note is the owner execution
sequence for the frozen plan. Acceptance stays B0-B6. Implementation,
worktree creation, and simulation have not started.

## Requirement

- Normative plan: `docs/plans/master_pack_baseline_seed_chain_recovery.md`
  at `ecab808d7ca6b35ef86645fb602b83b9e0762b94`. That commit adds only this
  plan file on top of `b1de4cb`.
- Scope is BASELINE only: startup and perception enablement, measured map
  handoff, one frozen two-box inch20 run, commit, evidence, and close.
- SEED-CHAIN stays undispatched. Seed-chain, wrist-yaw ranking, Atlas
  retuning, TF retuning, box-type changes, safety-threshold changes, and
  control-gain changes are outside this task.
- Pass is the AND of B0-B6 on one frozen commit. This is one functional
  witness, not a reliability estimate. A miss is `blocked` at the first
  unmet gate.
- Code edits happen in `/tmp/elfin-master-pack-baseline-g1` checked out at
  `b1de4cb`. Mailbox events and this note stay in the primary workspace.
  The primary index and other agents' uncommitted files stay untouched.

## Execution

1. Snapshot, read-only, into
   `docs/status/evidence/master_pack_recovery/2026-10-13_g1/00_snapshot/`:
   primary HEAD, tracked diff stat, untracked names, old worktree
   `/home/adamliao/work/elfin_master_b1de4cb` revision, and SHA256 of each
   path named in its `BASELINE_OVERLAY.md`. Do not overwrite
   `docs/status/evidence/base_container_tf/2026-10-13_master_b1de4cb_baseline/`.
2. Create the worktree at `b1de4cb`. Before any launch, inspect
   `pgrep` for `ros2 launch luggage_gazebo`, Ignition/Gazebo, and
   `/tmp/elfin_humble_sim.pid`. If another stack owns the slot, wait.
   Do not call an unconditional `scripts/stop_sim.sh` copied from an old
   runner.
3. Classify the old overlay. Bring forward only items this task must
   have, each with a behavioral test and a recorded hash:

   | Overlay item | Disposition |
   |---|---|
   | `scene_tf_deploy_update.yaml`, atlas runtime, npz, yaml, URDF | Freeze as deploy_update yaw-180 assets after hash match |
   | YOLO `yolov8s-world.pt` and CLIP vendor | Keep by install path plus SHA256 and restore steps |
   | `pack_eval_driver.py` QoS local-import crash and `--frame-runtime` / `--frame-peer` | Reimplement the minimum on `b1de4cb` and cover with B0 call tests |
   | `robot_poses.baseline_update.yaml` identity bound to the deploy_update scene | Required for goto CAS; B0 pose identity pass and fail |
   | inch20 catalog entry, `INCH_SIZE_TIERS`, `suitcase_loafbrr_inch20` model and textures | Required for spawn resolution; B0 catalog pass and fail |
   | `place_smoke_driver.py` +161 lines | Leave out |
   | `pydeps-frozen` symlink and seed-chain files | Leave out of the scored tree |

4. B0 offline, before Gazebo: driver construction, frame-runtime CLI,
   installed-module identity, pose identity, and inch20 catalog. Each
   class needs one real passing call and one related failure call.
5. Perception, still offline. Copy `/tmp/cam_diag_frame.png` into the
   evidence directory when the file still exists and record its SHA256.
   If it is gone, record `missing` and do not substitute another frame.
   Run the same weights, prompts, thresholds, and color/size preprocessing
   through the raw model and the production segmenter. Save bbox,
   confidence, class, mask, geometry source, authorization reason, and
   stamps. Label the first divergence as observed, source-established, or
   hypothesis. If that still frame is insufficient, one non-scored static
   pickup observation may capture a joined RGB, depth, camera info, TF,
   detection, and mask. That observation is inside the 90-minute rehearsal
   budget and is not an n=3 or 20-box run.
6. B1-B3 offline or in a non-scored stack: repeated authorization,
   missing-mask / hold-only / invalid-height refusals, legal versus
   zero-voxel map writes, failed add, pending versus confirmed consume,
   and one obstacle insert/remove collision pair. A planned pose written
   only to the ledger is diagnostic. BASELINE passes only when the next
   box consumes a live depth update or a verified measured commit.
7. Non-scored rehearsal: static observe, then one box and its map commit.
   Active wall clock for startup and wiring is 90 minutes; queue time is
   excluded. The same unexplained failure is not restarted. At the limit,
   stop and report `blocked`. Readiness sample is 10 seconds with exactly
   one `/clock` publisher, at least 10 increasing stamps each for camera
   and inference, observe pose reached, and frame, atlas, and install
   identity matched. Record rates; do not treat them as a performance gate.
8. Commit the enablement. The experiment worktree must have tracked
   dirty=0 and no undeclared untracked code or config. Evidence files are
   allowed. Then run the single scored command from the frozen commit:

   `pack_eval_driver --frame-runtime --frame-peer pack_eval_driver
   --observe-pose pickup_observe_sim --sequence-ids inch20 --max-boxes 2
   --goto-timeout 60 --seed 0 --auth-max-attempts 8
   --auth-max-elapsed-sec 8 --scene-tf-config <frozen yaml>
   --out docs/status/evidence/master_pack_recovery/2026-10-13_g1/score/`

   Environment: ROS Humble, headless Gazebo, `ROS_DOMAIN_ID=7`,
   deploy_update yaw-180, `bbox_fill`, Atlas `hash_policy: strict`,
   inch20, `yaw_mode=discrete`, `size_mode=catalog` for spawn only.
   If the driver cannot stop at the first box failure, add that option
   and its test during rehearsal, then freeze again before scoring.
9. Scoring wall clock is 20 minutes. The first failed box ends the run.
   Startup failure before the first box request does not consume a scored
   sample and stays inside the rehearsal budget. After the evidence
   manifest is flushed, stop only this run's processes. B6 requires
   `capture_complete=true`, `replay_possible=true` for any failure that
   occurred, driver exit 0 on pass, and zero owned sim or bridge leftovers.

## Changed

- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/agents/eng/2026-10-13_1645_master-pack-baseline-g1-plan.md`

## Verification

- `scripts/agent_start.sh --thread 2026-10-13_1639_master-pack-baseline-g1.md --role eng --agent cursor --model grok-4.7 --cli cursor`: pass, started `2026-10-13T16:45:15+08:00`.
- `git rev-parse` of `b1de4cb9f9ea17e4b3aae277a4306574284ca812` and `ecab808d7ca6b35ef86645fb602b83b9e0762b94`: both resolve; the plan commit is a descendant and its only change is the plan file.
- Claim preflight: `status=open`, `kind=subtask`, `dispatch_ready=yes`, owner `eng/cursor/grok-4.7`, `depends_on=none`, generation 1 is the only runnable `MASTER-PACK-20261013/BASELINE` thread, mailbox row matches, no prior Claim.
- not run: worktree, B0-B6, rehearsal, and the scored two-box run. This turn records the plan only.

## Result

- open. Claimed generation 1 against plan `ecab808d7ca6b35ef86645fb602b83b9e0762b94`. No product commit yet.

## Pointers

- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/plans/master_pack_baseline_seed_chain_recovery.md`
- `/home/adamliao/work/elfin_master_b1de4cb/BASELINE_OVERLAY.md`
- `docs/status/evidence/base_container_tf/2026-10-13_master_b1de4cb_baseline/`
