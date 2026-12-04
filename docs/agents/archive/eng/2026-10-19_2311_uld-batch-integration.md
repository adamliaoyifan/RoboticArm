# 2026-10-19 -- Buffered batch first training/evaluation campaign

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: ULD-BATCH-20261019
- subtask: INTEGRATION
- base_revision: 3cb4ec164359ef1073c3581b5d3f0eca69a8092e
- started_at: 2026-10-19T22:59:37+08:00
- completed_at: 2026-10-20T03:34:35+08:00

## Summary

Completed buffered volume-objective PPO implementation and the frozen three-seed
training/validation/test/baseline campaign. All 800 held-out evaluation batches
passed full geometry/accounting/reward replay. All predeclared paired improvement
gates passed on this synthetic workload; no robot feasibility claim.

## Requirement

Complete training and first held-out evaluation chain for bounded-buffer volume RL;
diagnose/fix defects and preserve problem/repair/effect evidence under pinned plan.

## Changed

- research/step-bpp-topk/topk/packing_rl/{evaluation,workloads,config,trainer,ppo}.py
- research/step-bpp-topk/scripts/topk/batch_campaign.py
- research/step-bpp-topk/tests/packing_rl/test_batch_evaluation.py
- research/step-bpp-topk/topk/packing_rl/README.md

## Verification

- Research implementation `b6ded5e`; all commands use
  `_artifacts/venvs/topk-core/bin/python` from research/step-bpp-topk.
- `-m pytest tests/packing_rl tests/topk -q`: 96 passed in integration02/pytest.xml;
  subsequent numeric-config repair: `-m pytest tests/packing_rl/test_batch_evaluation.py -q`:
  5 passed (one added test), integration02/focused.xml.
- `scripts/topk/batch_campaign.py run --config /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_batch_policy/runner_rehearsal_config/config.yaml --out /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_batch_policy/runner_rehearsal02`: completed three training seeds, validation selection, eight evaluations and report on small fixtures.
- Fresh-process train CLI resume from that seed0 best.pt to update2: matches full
  model tensors and metric history exactly; integration02/fresh_resume_audit.json.
- Fresh-process batch_campaign evaluate: success, fresh_evaluate/summary.json.
- Formal launch: `scripts/topk/batch_campaign.py run --config /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_batch_policy/campaign01/config.yaml --out /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_batch_policy/campaign01/run`.
  Unified exec session handle 39226; poll this handle, do not restart on an empty log.
- Independent artifact audit prepared at docs/status/evidence/uld_batch_policy/audit_campaign.py;
  verifies checkpoint selection/finite changed weights and replays every saved test
  action through scheduler and authoritative geometry, checking reward/volume equality.
  Small rehearsal passes; deliberately corrupted reward and outside-hull pose are
  both rejected (integration02/audit-negative-controls.json). No training source changed.
- Formal seed0 initial validation: 100 cases, mean utilization 0.3730373365685557;
  at last observed update5/2560 steps, losses/gradients finite. This is not final test.
- Seed0 update36/18432 steps: mean validation utilization 0.3830688407581192.
  Independent replay audit verified 100 cases, 5519 decisions, 3080 placements,
  all geometric commits/accounting/reward-volume identities valid. Exploratory
  paired validation delta vs initial is +0.0100315 (CI [0.0007129,0.0191186]);
  not a held-out test/baseline improvement claim. At update38 the original session
  39226 remained live and continued training. No implementation changes during run.
- Seed0 update72/36864 steps: mean validation utilization 0.3802147220714262;
  best checkpoint correctly remains update36. Exact workload content hashes show
  500/100/100 unique train/val/test sequences with no cross-split duplicates.
  Independent geometry/scheduler replay of validation72 also passes. This is a
  validation-only observation; continue fixed campaign without post-hoc tuning.
- Seed0 completed: 110 updates/56320 steps, final validation 0.3777015381718254,
  best remains update36 (0.3830688407581192). Checkpoint audit verifies finite changed
  weights, finite metrics and unchanged identities; wall3924s including validation1864s.
  The campaign automatically started seed1; session39226 remains the live handle.
  One ad-hoc audit initially lacked research on sys.path, corrected without affecting
  training; failure and successful audit are preserved under campaign01.

- Seed1 validation at update36 completed 100 batches, mean utilization 0.38846136888842603 (initial 0.29125207062292935). Independent action replay checked 5,470 transitions and 3,140 placements: geometry, scheduler accounting and volume-delta reward all passed. This is validation-only evidence, not held-out baseline superiority. Evidence: `docs/status/evidence/uld_batch_policy/campaign01/seed1_validation36_audit.json`.

- Seed1 validation72: 100 cases, mean utilization 0.3841201249829486. Checkpoint read confirmed best remains update36 (0.38846136888842603). Training resumed. Ad hoc audit import/key errors corrected without modifying training; details in `campaign01/seed1_validation72_selection_audit.json`.

- Seed1 validation108 completed 100 cases at mean utilization 0.39007339246254397, exceeding validation36. Read best.pt with the research environment and verified `updates=108`; training resumed to update109 without reported failures.

- Seed1 completed 110 updates / 56,320 steps and five validation checkpoints; best update108=0.39007339246254397, final update110=0.3873110939618031. Audit verified finite metrics/changed finite weights, matching checkpoint identities/config hashes and correct selection (`campaign01/seed1_training_audit.json`). Campaign automatically started seed2.

- Seed2 validation36: 100 cases, mean utilization 0.3824209336247797 (initial 0.3481894948845515). Independent replay passed 5290 transitions and 3055 placements; geometry, accounting and reward identity valid (`campaign01/seed2_validation36_audit.json`). Training resumed.

- Seed2 validation72 completed 100 batches, mean utilization 0.37365418403187023, below update36=0.3824209336247797. Checkpoint read confirmed best remains update36. Validation regression is observed, not attributed to a software defect; frozen campaign continues.

- Seed2 validation108: 100 cases, mean utilization 0.3866411459504438, improving over validation36. Direct checkpoint read verified best.pt update108. Remaining final update110 validation and held-out campaign still pending.

- Seed2 completed 110 updates / 56,320 steps; best is final update110=0.3916022173921407. Audit verified finite metrics/changed finite weights, matching identities/config hashes, and correct selection (`campaign01/seed2_training_audit.json`). All three training seeds complete; formal held-out test-seed0 started automatically.

- First formal held-out model evaluation completed: seed0 100 test cases, mean utilization 0.3829713445017548, median 0.37491602201410945, P10 0.28578110724495487 (`campaign01/run/results/seed0/summary.json`). Runner advanced to test-seed1. Baseline comparison and final trace audit still pending.

- Second formal held-out model evaluation completed: seed1 100 test cases, mean utilization 0.38798292120566885, median 0.39935517266174075, P10 0.279204263462692 (`campaign01/run/results/seed1/summary.json`). Runner advanced to test-seed2; baseline comparison and final audit pending.

- Third formal held-out model evaluation completed: seed2 100 test cases, mean utilization 0.38748506389613296, median 0.3952938625565141, P10 0.2767025173718121 (`campaign01/run/results/seed2/summary.json`). All three learned policies tested; runner advanced to baseline-random0. Baseline comparison and full trace audit pending.

- Random baseline seed0 completed 100 held-out batches, mean utilization 0.31559124969041 (`campaign01/run/results/random0/summary.json`). Runner advanced to baseline-random1. Full random aggregate, heuristic baselines, paired CIs and audit remain pending.

- Random baseline seed1 completed 100 held-out batches, mean utilization 0.3156912472083634 (`campaign01/run/results/random1/summary.json`). Runner advanced to baseline-random2; full comparisons remain pending.

- Random baseline seed2 completed 100 held-out batches, mean utilization 0.3165928675966551 (`campaign01/run/results/random2/summary.json`). All three random seeds complete; runner advanced to baseline-low_deep. Two heuristic baselines, paired report and final audit remain pending.

- Low/deep heuristic completed 100 test batches, mean utilization 0.3684249675224127 (`campaign01/run/results/low_deep/summary.json`). Runner advanced to final baseline-volume_greedy; paired confidence intervals and complete audit still pending.

- Final `git -C research/step-bpp-topk diff --check` and task-scoped primary diff check: pass.
- `scripts/check_agent_contract.sh`: 117 pre-existing issues, no task path in errors; `campaign01/agent_contract_final.txt`. No claim of workspace-wide compliance.

## Result

- pass at research commit `b6ded5e9cbdb624fd7388f1725be5037d4f1ba49`.
- Primary pinned plan commit `4fe31bb439c61d4c0faf8b39441a72521393bafa`.
- Three training seeds: 110 updates / 56,320 steps each. Test means
  0.3829713445 / 0.3879829212 / 0.3874850639. Random mean 0.3159584548,
  low/deep 0.3684249675, volume greedy 0.3688006007.
- Formal exec session39226 exited0. All environments closed; worker teardown
  recorded in each training manifest. No Gazebo or hardware launched.
- Full audit: 800 batches, 48,966 decisions, 23,054 placements, all valid.
  Source identity and recomputed metrics pass; 77 supply-limited / 23 overcapacity
  batches are separately reported. Formal run wall time 15,637.48 seconds.
- Final postprocessing from workspace root with
  `research/step-bpp-topk/_artifacts/venvs/topk-core/bin/python`:
  `docs/status/evidence/uld_batch_policy/audit_campaign.py docs/status/evidence/uld_batch_policy/campaign01/run --out docs/status/evidence/uld_batch_policy/campaign01/final_audit.json`: pass;
  `docs/status/evidence/uld_batch_policy/plot_campaign.py docs/status/evidence/uld_batch_policy/campaign01/run --out docs/status/evidence/uld_batch_policy/campaign01/plots`: pass, PNG visually inspected;
  `docs/status/evidence/uld_batch_policy/summarize_supply.py docs/status/evidence/uld_batch_policy/campaign01/run/results --out docs/status/evidence/uld_batch_policy/campaign01/supply_summary.json`: pass.
- Completion evidence script was executed as `/tmp/finalize_uld_evidence.py` and
  preserved as `docs/status/evidence/uld_batch_policy/completion_audit.py`; pass.
- Unresolved scope/quality limitations and repaired defects are in ISSUES.md;
  finite-budget convergence and real-robot feasibility are not claimed.

## Pointers

- docs/plans/2026-10-19_uld-batch-first-chain.md
- docs/agents/discuss/2026-10-19_2252_uld-batch-integration.md
- docs/status/evidence/uld_batch_policy/ISSUES.md
- docs/status/evidence/uld_batch_policy/campaign01/budget.json
- docs/status/evidence/uld_batch_policy/campaign01/run/campaign.json
- docs/status/evidence/uld_batch_policy/campaign01/run.log
- docs/status/evidence/uld_batch_policy/integration02/rehearsal_audit.json
- docs/status/evidence/uld_batch_policy/audit_campaign.py
- docs/status/evidence/uld_batch_policy/plot_campaign.py
- docs/status/evidence/uld_batch_policy/campaign01/seed0_validation36_audit.json
- docs/status/evidence/uld_batch_policy/campaign01/seed0_validation72_audit.json
- docs/status/evidence/uld_batch_policy/campaign01/seed0_training_audit.json

- docs/status/evidence/uld_batch_policy/SUMMARY.md
- docs/status/evidence/uld_batch_policy/campaign01/final_audit.json
- docs/status/evidence/uld_batch_policy/campaign01/completion_audit.json
- docs/status/evidence/uld_batch_policy/campaign01/run/results/report.json
- docs/status/evidence/uld_batch_policy/campaign01/plots/training_and_test.png
