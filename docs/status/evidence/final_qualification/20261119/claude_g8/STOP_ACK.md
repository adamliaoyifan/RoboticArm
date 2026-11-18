# StopAck — GEN8 evaluator terminal close (2026-11-19)

- The frozen serial owner ran exactly once (04:36:05, `owner_campaign.log`) and
  reached its terminal state: verdict **PASS** (`serial_case_ownership`,
  `DECLARED_CASES_FINISHED`), 0 signals sent, no control stop needed. All three
  additional fresh mixed seeds finished as qualified `bounded_sequence_stop /
  search_incomplete` refusals: seed0 2/30 (inch20, carryon; box3 standard
  refused), seed1 0/30 (box1 large refused), seed2 2/30 (inch20, standard; box3
  inch28 refused). Each case: capture_complete=true, missing=[],
  residuals_after=[], reference audit PASS complete.
- The GEN8 primary objective is verified on all three fresh worlds:
  **failure_window.json PASS per actual per-topic coverage** — all five required
  topics ≥12.78 s pre / ≥27.87 s post, max gap 0.318 s, after the repaired
  25.03 s failure-stationary capture hold. Coverage was read from per-topic
  records, never bag-wide duration or manifests. Every case had an actual
  refusal; no invented no-refusal pass.
- **Explicitly no later action by this evaluator**: no owner re-invocation or
  override of the terminal state, no rerun/retry of seed0/1/2 or any prior
  generation's cases, no repair, no extra case, no simulation/rehearsal sibling,
  no process signaling (`pgrep`/`pkill`/`kill` unused throughout GEN8), and no
  edits to source/tests/tools/install/config/thresholds.
- Scope limits preserved: owner PASS is list completion only — no
  physical-full, capacity, density, success-rate, arbitrary-mix acceptance or
  margin claim; GEN6 scoped three-box functional 3/3 remains separate qualified
  reuse; seed1 contact evidence stays not_evaluated (execution not reached,
  never collision freedom); global frame-27 remains open; boxes 4–30 of each
  sequence not evaluated (search refused first).
- Prior attempts stay preserved and unspliced: GEN6 seed0/1 and GEN7 seed2
  retain their original flags and root adjudication (absent pre-failure
  windows); GEN6 attempt-1 seed2 remains engineering_preempted (16.4479 s
  consumed, no refund).
- Durable raw inputs for root's layout/candidate/native analysis: `capacity-0/`,
  `capacity-1/`, `capacity-2/` (driver CDR + observer records, sensor windows,
  failure snapshots + raw SQLite, reference audits, metrics, runtime journals),
  `owner_result.json`, `timing-capacity-{0,1,2}.json` + logs,
  `owner_campaign.log`, `summary.json`, `REPORT.md`, `artifact_inventory.json`.
- This StopAck releases the artifact freeze: no future actions are planned or
  implied by this evaluator. Root consolidates, adjudicates and commits.
