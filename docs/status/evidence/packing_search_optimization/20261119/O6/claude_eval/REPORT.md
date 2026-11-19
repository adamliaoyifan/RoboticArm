# PACKING-SEARCH-20261119 EVAL generation1 — evaluator REPORT

- Owner: `test/claude/glm-5.3` via Claude Code (read-only evaluator)
- Thread: `docs/agents/discuss/2026-11-19_1255_packing-search-claude-g1.md`
- Contract: `O6/evaluator_contract.json` SHA-256
  `80766075ba6f60333726c99dbf4b41ba96feebdb7682573efe2174be5a7562c8`
  (verified before launch and by owner before each case)
- Artifact: `d8f60324` + archived actual bytes; 7439 protected files frozen
- Campaign: `packing-search-20261119-new-original3-mixed10`, run ONCE from
  `O6/commands.json` (argv in `launch_record.txt`); rehearsal/gates NOT rerun

## Headline verdicts

- Campaign owner: **PASS / DECLARED_CASES_FINISHED** (4/4 cases reached owner
  classification; `signals_sent=0` on every case — all terminations natural).
- Frozen product report (`packing_search_report.json`): **FAIL**, rules
  `REPORT_ORIGINAL3_OUTCOME`, `REPORT_FIRST3_INCOMPLETE:seed0`,
  `REPORT_FIRST3_INCOMPLETE:seed1`, `REPORT_FIRST3_INCOMPLETE:seed2`;
  completed product cases 0/4.
- Owner PASS is not product PASS. Every case terminated in the same bounded
  search stop; no case completed its first three placements.

## Per-case results

| case | exit | stop classification | completed prefix (cap) | case wall | product gate |
|---|---|---|---|---|---|
| original3 | 1 | search_incomplete (bounded_sequence_stop) | 2 / 3 | 949.2 s | FAIL (needs 3/3) |
| seed0 | 1 | search_incomplete (bounded_sequence_stop) | 2 / 10 | 1070.9 s | FAIL (first 3) |
| seed1 | 1 | search_incomplete (bounded_sequence_stop) | 0 / 10 | 152.3 s | FAIL (first 3) |
| seed2 | 1 | search_incomplete (bounded_sequence_stop) | 1 / 10 | 564.8 s | FAIL (first 3) |

Mixed-seed sequences retained the archived original-30 profile bytes
(verified by the report tool: `REPORT_SEQUENCE_PREFIX_MISMATCH` not raised);
each seed's exploration stopped well below the 10-box cap, so 10-box
exploration is incomplete in all three seeds by bounded stop, not by policy.

## Retained placements (observed floor footprint / support / gaps)

Five placements were retained in total. **No stack placement occurred in any
case** — every retained box has `bottom_z_floor_relative_container_m` ≈ 0
(|z| ≤ 1.2e-16), i.e. first-layer floor placements. Per-box selected
admission (from the recorded prepare responses):

| case/box | footprint m² | supported m² | support ratio | model | release gap |
|---|---|---|---|---|---|
| original3/1 | 0.18370 | 0.18370 | 0.9999999999988 | native_horizontal_contact_v1 | 0.05 m |
| original3/2 | 0.18352 | 0.18352 | 0.9999999999999 | native_horizontal_contact_v1 | 0.05 m |
| seed0/1 | 0.15783 | 0.15783 | 1.0 | native_horizontal_contact_v1 | 0.05 m |
| seed0/2 | 0.18351 | 0.18351 | 0.9999999999977 | native_horizontal_contact_v1 | 0.05 m |
| seed2/1 | 0.15804 | 0.15804 | 1.0 | native_horizontal_contact_v1 | 0.05 m |

First stack: none reached (all searches died before a second-layer
admission was accepted). floor/upper search phases are listed below per case.

## Terminal search analysis (candidate + branch reasons, separately)

All four terminal prepares returned `SEARCH_INCOMPLETE` against the 300 s
configured request budget (whole_preparation 291.4–292.1 s on the three
budget-exhausted ones). Candidate/admission branch reasons from each
terminal response's `trace_json`:

| case | admissions | accepted native candidates | branch reasons (refusals) |
|---|---|---|---|
| original3 box3 | 519 | 8 | release_envelope_outside_hull 260; release_envelope_volume_occupied 251 |
| seed0 box3 | 601 | 8 | outside_hull 327; volume_occupied 260; volume_unknown 6 |
| seed1 box1 | 8 | 8 | none — all 8 admissions accepted, yet search incomplete |
| seed2 box2 | 568 | 4 | outside_hull 346; volume_occupied 212; volume_unknown 6 |

Search phases (terminal request): original3 floor 229.9 s + upper 58.2 s;
seed0 floor 231.5 s + upper 58.2 s + floor_continuation 18.3 s; seed1 floor
291.7 s only; seed2 floor 231.5 s + upper 58.4 s + floor_continuation 48.6 s.

Candidate pool counts at terminal request: original3 up to 6022, seed0 up
to 3610, seed1 7444, seed2 up to 5402 (placement_batch totals,
status `PINNED_MAP_SAME_REQUEST` throughout).

seed1 is qualitatively different: it stopped at 75.66 s (not budget
exhaustion) with all 8 bound admissions accepted and
`native_planner.carry_connection` 53.78 s as the dominant stage — native
candidates existed but carry connection never completed. seed2's terminal
request also shows `carry_connection` 180.73 s. original3's third-request
stage unions (candidate_geometry 134.77 s, placement_frontier 103.90 s)
match root's supplemental analysis exactly.

## Timing (per stage / native / trajectory / execution / carry)

Host interval accounting (timing_report.py, coverage `complete`, 0 missing
on all four cases; `actual_timeout_count=0`,
`actual_timeout_branch_status=not_evaluated` — NE, since no actual timeouts
occurred to branch on):

| case | wall s | covered union s | overlap s | unassigned s | union+unassigned−wall |
|---|---|---|---|---|---|
| original3 | 949.171 | 922.641 | 0.000 | 26.529 | 0.0e0 (≤1e-6 ✓) |
| seed0 | 1070.947 | 1043.491 | 0.000 | 27.456 | 0.0e0 (≤1e-6 ✓) |
| seed1 | 152.289 | 125.269 | 0.000 | 27.020 | 0.0e-6 range (≤1e-6 ✓) |
| seed2 | 564.802 | 538.558 | 0.000 | 26.244 | 0.0e0 (≤1e-6 ✓) |

Driver stage times (major): original3 box1_prepare 30.89 s / box1_execute
177.83 s / box2_prepare 33.81 s / box2_execute 264.50 s / box3_prepare
298.00 s (refused) / failure_stationary_capture 25.03 s; seed0
prepares 23.16/106.84/295.50 s with executes 172.1/294.6 s; seed1 single
failing prepare (75.66 s response; host account 75.51 s); seed2 prepare
33.16 s + execute 130.9 s + failing prepare 295.27 s.

Preparation host accounts: `configured_budget_s=300.0` each; unassigned
0.14–0.37 s per prepare. Execution stage breakdown (per placement):
`ADMITTING_PREPARED_PLAN` 2.7–3.5 s, `validate_start` 5.3–7.0 s,
`execute_leg` totals 91.8–249.3 s (approach/carry/retreat legs; no separate
carry stage exists at execution level — carry-specific work is visible in
prepare-side `native_planner.carry_connection` unions above),
`confirm_attachment` ~0.5 s, vacuum/release pending 2.4–6.2 s each,
`apply_release_and_validate_retreat` 6.5–8.9 s, `post_place_explore`
interior probes 9.1–114.9 s. Settling measured on every placement
(~0.50–0.57 s, 31–42 samples). Native boundaries recorded: original3
atlas_ik 6 / local 11 / connection 19 / aperture_ik 105 / certification 2;
seed0 32/14/12/54/2; seed1 25/8/4/696/2; seed2 12/9/75/399/2. Joint travel
(rad) per case in `summary.json`/`timing_facts.json`.

## Stop classification and NE discipline

Every case: owner classification `bounded_sequence_stop`, driver
`stop_classification=search_incomplete`, capture_complete true, missing [],
residuals_after [] — captures durable, teardown clean, campaign advanced
per contract. Failure evidence retained before cleanup
(`failure_stationary_capture` pass on original3; observer_failure windows
on all seeds; `latest_boundary_capture_errors` empty). Measurements that do
not exist are reported `not_evaluated` (actual-timeout branching). No
full-capacity, population-reliability, or historical-parity claim is made:
this is a finite four-case functional gate, failed 0/4 at the first-three
threshold. Product code unchanged; final protected hash audit 7439/7439
files, 0 missing, 0 drift (`final_hash_audit.json`).

## Artifacts

- `launch_record.txt`, `campaign_stdout.log` — exact campaign argv, once
- `owner/result.json`, `owner/<case>.log` — owned campaign records
- `campaign_result.json` — owner terminal result (PASS/DECLARED_CASES_FINISHED)
- `report_cli_output.txt`, `packing_search_report.json` — product report (FAIL)
- `original3|seed0|seed1|seed2-timing.json` + `-timing-cli.txt` — timing (complete)
- `prepare_facts.json`, `timing_facts.json`, `extract_case_facts.py` — read-only extraction
- `final_hash_audit.json`, `summary.json`, `STOP_ACK.md` — closure evidence
