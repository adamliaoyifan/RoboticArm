# S3 scoring coverage (Q-20261102-2)

The fixed 20-row table is unchanged (see `../implementation_g4/COVERAGE.md`).
This document covers what S3 ADDED for the 2026-11-03 0715 review's four
pre-scoring integration items, and where each row's evidence now comes from.

## 1. Formal O8/O5/O6 judges (no more passed==total summaries)

| Row | Sources | Judge | Health vs fault |
|---|---|---|---|
| Formal.O8 | `scoring_run01/o8/runs.json` + `o8/probe-content/*` | `repair_s0_judge.judge_o8` recomputed with `artifact_dir` pointed at the run dir: 3 runs, 30 saturation frames, 3x3 holds, probe content re-decoded from lossless files (sha, region-derived cell counts, state domain, finite odds) | A directory with content but no `runs.json` = started-but-missing = **fail**; an empty/absent dir with an orchestrator skip record = not_evaluated |
| Formal.O5 | `scoring_run01/o5/<gid>.json` per group + raw `o5/<gid>/cumulative/samples.yaml` + `o5/<gid>/fNNN/cold-NNN/samples.yaml` | `repair_s0_judge.judge_case("o5_campaign")` against the FIXED 4-group plan (`_expected_matrix_groups`), plus `_raw_group_problems`: assembled columns re-derived from raw rows 3..32, cold raw sample per scored index | 9 pseudo-summary counterexamples (passed==total of 0/true/30) all **fail**; short columns, missing colds, doctored columns, missing groups all **fail**; only the full 4-group raw-verified set passes |
| Formal.O6 | same layout, 96 fixed groups (2/5 cm; 1 cm stays out) | same judges against the 96-group plan | O5 dependency stop records not_evaluated with its reason; budget-exhausted-before-start records not_evaluated with the estimate; anything started that is incomplete **fails** |

Tests: `test_freespace_s3_offline.py` (nine counterexamples, healthy full
control, short/doctored/missing negatives, dependency and budget semantics).

## 2. Report version switch

- The gen4 qualification root and its verdict.json are PRESERVED history;
  the formal report is a separate `scoring_run01/verdict.json` bound to
  `run_manifest.json` (run_id, qualification_root pointer, freeze binding,
  input_manifest SHA).
- A first formal result turning not_evaluated into pass/fail is a NEW run,
  not tampering. A same-run rewrite is caught: `verdict_run_mismatch`,
  `verdict_input_manifest_mismatch`, `verdict_row_mismatch_<row>`.
- The judge exit code is nonzero on any failing row (`any_row_failed`);
  not_evaluated never launders it to 0.
- `Evidence.validity` at a formal root judges the S3 binding: gen4 product
  binaries byte-identical to the reviewed freeze + `FREEZE_S3.json` groups
  (tools/inputs/commands) byte-matched. At the qualification root the row
  keeps its original semantics.

## 3. Unified budget, single lock, stop rules, input manifest

- `score_orchestrator.py`: ONE flock hold of
  `/tmp/elfin-occ-backend-perf.lock` for the whole formal measurement; the
  budget clock starts AFTER the lock is held (lock wait is not budget). No
  executor on the formal path acquires the lock (`freespace_campaign`,
  `campaign_executor`, `live_schedule` are lock-free; the historical
  `o6_matrix.O6Campaign` is not on the path).
- Stage order campaign(P/H->R->L) -> o8 -> o5 -> o6 -> judge with ONE
  480-minute budget. Pre-start estimates gate every stage: a stage that
  cannot finish in the remaining budget is never started and is recorded
  not_evaluated with its estimate. The 120-minute L soak is never cut.
- Stop rules: P failure stops R/L inside the campaign runner (its recorded
  `skipped` detail becomes the not_evaluated reason); O5 failure stops O6
  (`o5_dependency_failed_exit_N`); O8/O5 are safe stages and continue.
- `input_manifest.json`: every frame file by SHA and box tag, the per-stage
  stamp mapping rules and counts, query box models and yaws -- the
  verifiable lossless generation rule for the formal workload.
- `ACTUAL_COMMANDS.log` + per-stage `logs/` + `run_manifest.json` records:
  argv, env markers, start/end, exit codes, duration, env snapshots
  (loadavg/governor/nproc before and after each stage).

## 4. Freeze and unchanged product

- `FREEZE_S3.json` records: the bound candidate head, the gen4 freeze SHA,
  the NEW/changed scoring tools, the six input frames, and the scoring
  COMMANDS itself. The gen4 freeze is never overwritten.
- Every scoring entry re-verifies byte-for-byte that the gen4 PRODUCT
  binaries, fixtures and frames are unchanged; the orchestrator re-verifies
  the binary SHAs again before the first sample. Rebuilding or editing the
  product is a new candidate, not this one (refused).
- Offline-summary-only changes keep the original four-operation O9 (product,
  collection, timing and measured binaries unchanged -- bound by the gen4
  freeze SHAs); nothing on the measurement path changed.

## Verification chain per entry

- `score-rehearsal`: bounded same-source wiring run through the SAME
  orchestrator/judges; formal rows must NOT pass on it.
- `judge <root>`: recompute the 20 rows from files, write + cross-check.
- `verify`: pseudo-summaries (the review's nine values), same-run run_id
  tamper, deleted raw samples -- every class refused by the real path.
- `budget`: the fixed stage plan and estimates.
