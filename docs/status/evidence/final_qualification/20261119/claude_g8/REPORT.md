# GEN8 final qualification — three additional fresh mixed seeds (report)

Owner test/claude/glm-5.3 (claude-code), thread
`docs/agents/discuss/2026-11-19_0434_final-qualification-claude-g8.md`, claimed
2026-11-19T04:34:21+08:00. Plan `docs/plans/FINAL_QUALIFICATION_G8_20261119.md`
@485db91c. Base 4e177cbc (FAILURE-WINDOW-REPAIR=1 pass, collector runtime
8c73189b). Read-only generation: source/tests/tools/install/config/thresholds
untouched; only evidence, role lifecycle and this report were written.

## Pre-launch verification (all before the single owner invocation)

- Frozen contract `campaign.json` verified against actual files: **2337/2337
  sha256 match, 0 missing, 0 mismatch** (`frozen_files` dict, incl. the
  workload-0/1/2 profiles and all product/native/observer/driver bytes).
- `control.json` state `run`; slot free (`prelaunch_identity.json`: frozen_count
  2337, mismatch [], `pidfile_absent: true`).
- `storage_preflight.json`: existing tree 11.78 GB < 32 GiB (leaves 3×32 GiB),
  campaign budget 128 GiB, free 859.87 GB.
- Owner output `owner/` and `owner_result.json` did not pre-exist; single
  invocation launched 04:36:05 (`owner_campaign.log`), no sibling
  simulation/rehearsal, no retry, no rename, no process signals at any point.

## Owner invocation (single)

`qualification_campaign.py --contract …/campaign.json --control …/control.json
--output …/owner --result-json …/owner_result.json` → terminal
**verdict PASS, scope `serial_case_ownership`, reason `DECLARED_CASES_FINISHED`**,
contract_sha256 `18237f8a20ceb481e44188bce2cf0db44dbc93fc8ad7ab8b803e9d5271a2b9a8`.
Campaign wall 2361.2 s (04:36:05→05:15:04). `signals_sent: 0` for every case; no
control stop was needed; each case ran inside its 27600 s whole-case bound
(max observed child span 1044.2 s).

**Owner PASS measures list ownership/completion only.** All three cases are
qualified `bounded_sequence_stop` outcomes; this is not product success, not
physical full, not a capacity/density/success-rate claim.

## Case capacity-0 — additional-seed0 (workload-0, random_seed 0, cap 30)

Sequence begins inch20, carryon, standard, … (30-cap 5-ID×6 mix, yaw 0, no
jitter). Wall 944.86 s (child span 945.17 s); covered union 918.57 s, overlap 0,
unassigned 26.29 s. Startup admission OK (`STARTUP_CONTROLLER_PROBE_VERIFIED`).

- Box1 `inch20`: prepare PLAN_READY 29.0 s (bound_candidate 18.09 s,
  placement_candidates 1.96 s, atlas_augmentation 1.00 s, carry_connection
  5.75 s, whole_chain_certification 1.55 s, time_parameterization 0.20 s);
  execute 7 motions, planned 154.106 s vs actual host 154.532 s (ratio 1.00277;
  per-motion 1.00097–1.03479), execute legs 15.255/9.670/9.881/139.595/10.842/
  13.705 s, confirm_attachment 0.515 s, VACUUM_EFFECT_PENDING 5.029 s,
  validate_attached_suffix 5.083 s, confirm_release 0.522 s,
  RELEASE_EFFECT_PENDING 2.173 s, apply_release_and_validate_retreat 6.596 s.
- Box2 `carryon`: prepare PLAN_READY 58.7 s (bound_candidate 38.47 s,
  carry_connection 14.53 s); execute 7 motions, planned 81.794 s vs actual
  82.239 s (1.00544); legs 27.222/11.079/11.230/58.477/12.487/14.394 s.
- Box3 `standard`: physics spawn 2.56 s pass; prepare **REFUSED**
  `RuntimeError:PREPARE:SEARCH_INCOMPLETE` after 294.3 s (bound_candidate
  278.83 s, contact_proposal 10.22 s, contact_quality 2.56 s);
  `failure_stationary_capture` 25.03 s pass.
- Stop `search_incomplete`; completed_boxes [1,2] → **2/30**; exit code 1,
  classified `bounded_sequence_stop`; capture_complete=true, missing=[],
  residuals_after=[].
- **failure_window.json PASS** (refusal stage box3_prepare, sim bracket
  883.13–883.14 s, clock_bracket_host_gap 0.0101 s, 4 bag files): per-topic
  actual coverage — color 12.784 s pre / 28.061 s post / gap 0.263 s; depth
  12.828/28.015/0.251; camera_info 12.788/28.057/0.278; joint_states
  (n=3536) 12.840/28.070/0.257; /tf (n=709) 12.830/28.060/0.267. All five
  required topics ≥10 s pre, ≥5 s post, gap ≤1 s — measured per topic, not
  bag-wide.
- **reference_audit.json PASS, complete=true**: 134 raw files hash-checked; two
  completed boxes each with unique execution directory joined by exact
  16-character plan prefix (post-release pose files 14 and 40); contact topic
  observed 1,047,231 messages (≥1 minimum), `proves_collision_freedom=false`.
- timing-capacity-0.json via `production/run.sh` (exit 0): coverage complete,
  missing []; 17 FJT goals (unique temporal + joint-name joins), 52 native
  boundary records, joint travel rad J1 23.789, J2 8.221, J3 16.323, J4 32.984,
  J5 23.251, J6 32.714.

## Case capacity-1 — additional-seed1 (workload-1, random_seed 1, cap 30)

Sequence begins `large`, inch28, carryon, … . Wall 368.21 s (child span
368.55 s); covered union 341.86 s, overlap 0, unassigned 26.35 s.

- Box1 `large`: physics spawn 2.66 s pass; prepare **REFUSED**
  `RuntimeError:PREPARE:SEARCH_INCOMPLETE` after 292.6 s (contact_proposal
  144.83 s dominant, bound_candidate 85.50 s, placement_candidates 1.37 s,
  atlas_augmentation 0.49 s); `failure_stationary_capture` 25.03 s pass.
- Stop `search_incomplete`; completed_boxes [] → **0/30** (zero executions);
  classified `bounded_sequence_stop`; capture_complete=true, missing=[],
  residuals_after=[].
- **failure_window.json PASS** (refusal stage box1_prepare): color 13.164 s pre
  / 27.879 s post / gap 0.243; depth 13.132/27.899/0.288; camera_info
  13.168/27.875/0.247; joint_states (n=3557) 13.210/27.900/0.231; /tf (n=713)
  13.190/27.900/0.231.
- **reference_audit.json PASS, complete=true**: 35 raw files; contact evidence
  `not_evaluated`, reason `execution_stage_not_reached`, 0 of min 1 messages —
  exactly the narrowly scoped pre-execution empty-contact exception; **not**
  collision freedom.
- timing-capacity-1.json via run.sh (exit 0): coverage complete, missing []; 0
  executions, 1 FJT goal, 730 native boundary records (search branches),
  measured joint travel ≤0.009 rad per joint (arm never left observe).

## Case capacity-2 — additional-seed2 (workload-2, random_seed 2, cap 30)

Sequence begins inch20, standard, inch28, … . Wall 1043.93 s (child span
1044.22 s); covered union 1017.84 s, overlap 0, unassigned 26.09 s.

- Box1 `inch20`: prepare PLAN_READY 43.4 s (carry_connection 20.14 s,
  bound_candidate 18.61 s); execute 149.7 s stage, 7 motions planned 71.951 s
  vs actual 72.305 s (1.00493), legs 14.698/9.408/9.287/56.601/10.448/12.813 s.
- Box2 `standard`: prepare PLAN_READY 211.0 s (carry_connection 186.64 s
  dominant, bound_candidate 18.64 s); execute 194.7 s stage, 7 motions planned
  100.664 s vs actual 101.162 s (1.00495), legs 26.933/10.488/11.111/72.853/
  12.390/15.104 s.
- Box3 `inch28`: physics spawn 2.55 s pass; prepare **REFUSED**
  `RuntimeError:PREPARE:SEARCH_INCOMPLETE` after 298.8 s (bound_candidate
  279.49 s, contact_proposal 10.98 s); `failure_stationary_capture` 25.03 s
  pass.
- Stop `search_incomplete`; completed_boxes [1,2] → **2/30**; classified
  `bounded_sequence_stop`; capture_complete=true, missing=[], residuals_after=[].
- **failure_window.json PASS** (refusal stage box3_prepare): color 12.881 s pre
  / 28.227 s post / gap 0.318; depth 12.857/28.247/0.286; camera_info
  12.884/28.222/0.256; joint_states (n=3560) 12.910/28.280/0.249; /tf (n=713)
  12.870/28.270/0.269.
- **reference_audit.json PASS, complete=true**: 147 raw files; two completed
  boxes with unique plan-prefix joins; contact observed 1,242,741 messages,
  `proves_collision_freedom=false`.
- timing-capacity-2.json via run.sh (exit 0): coverage complete, missing []; 17
  FJT goals, 334 native boundary records, joint travel rad J1 19.212, J2 5.946,
  J3 20.014, J4 15.525, J5 17.867, J6 29.910.

## Failure-window repair verification (primary GEN8 objective)

All three refusal windows are actual per-refusal measurements on fresh worlds
with the repaired collector (base 4e177cbc / runtime 8c73189b):

| case | refusal stage | min pre (s) | min post (s) | max gap (s) | verdict |
|---|---|---|---|---|---|
| seed0 | box3_prepare (standard) | 12.784 | 28.015 | 0.278 | PASS |
| seed1 | box1_prepare (large) | 13.132 | 27.875 | 0.288 | PASS |
| seed2 | box3_prepare (inch28) | 12.857 | 28.222 | 0.318 | PASS |

Every case had an actual refusal, so no not_evaluated-by-no-refusal case exists.
Coverage was read from the per-topic `failure_window.json` records (unique
timestamps, pre/post lower bounds, max window gap), never inferred from
bag-wide duration, manifest flags or latched TF — the exact GEN6/GEN7 defect.
The 25.03 s `failure_stationary_capture` hold plus pre/post/final snapshot
receipts produced ≥12.7 s pre and ≥28 s post on all five required topics in all
three cases.

## Scoped reuse and history (nothing rerun, nothing spliced)

- GEN6 scoped three-box 3/3 functional PASS, native 11/11, frame baseline
  50/50, CP5 STARTUP_READY rehearsal remain qualified reuse by unchanged
  product/native/launch/readiness identities (2275 source files, frozen 2337).
- GEN6 seed0/1 and GEN7 seed2 retain their original reports/manifests and their
  root-adjudicated status: per-topic pre-failure windows were absent there;
  GEN8 is prospective requalification after collector repair, not re-scoring.
  GEN6 attempt-1 seed2 remains engineering_preempted (16.4479 s consumed); no
  refund/retry/splice of any prior case occurred or is claimed.
- Offline 656 exact parents / 153 subtests, 273 install checks and native
  short-cache controls were pre-qualified by engineering (4e177cbc) and were
  neither rerun nor modified here.

## Not evaluated / not claimed

- No case reached 30; all stops are bounded qualified sequence stops. No
  physical-full, arbitrary-mix acceptance, capacity, density, success-rate or
  margin claim is made. The finite 3-box functional scoped pass (GEN6) remains
  separate from these arbitrary-mix explorations.
- Seed1 contact evidence not_evaluated (execution never reached); no collision
  freedom is claimed anywhere.
- Boxes 4–30 of every sequence: not evaluated (search refused before prepare
  completion); candidate/branch layout detail is left to root's offline
  analysis per plan.
- Global frame-27 migration obligations remain pending.

## Closeout

`summary.json`, `artifact_inventory.json` (+ `.sha256`), role note
`docs/agents/test/2026-11-19_0530_final-qualification-gen8-claude.md`,
authoritative Result via `scripts/agent_complete.sh`, and `STOP_ACK.md`
explicitly releasing the artifact freeze. No further action after the terminal
Result; root consolidates and commits.
