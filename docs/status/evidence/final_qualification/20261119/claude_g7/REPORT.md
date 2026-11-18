# GEN7 final scoped qualification — one additional mixed seed2 (report)

Owner test/claude/glm-5.3 (claude-code), claimed 2026-11-19T04:08:26+08:00, thread
`docs/agents/discuss/2026-11-19_0406_final-qualification-claude-g7.md`, plan
`docs/plans/FINAL_QUALIFICATION_G7_20261119.md`@e43dba6b (base 81b38e9a,
engineering 67ebb75f, evidence repair 81b38e9a). Evidence root = this directory (A).
Scope: exactly one additional fresh-world seed2 workload through the frozen serial
owner, plus explicit scoped reuse of qualified GEN6 results. GEN4/5/6 original
verdicts and manifests are untouched; old GEN6 original verdict remains blocked.
Global frame-migration-27 debt remains open throughout. **No success rate is claimed
 anywhere in this report.**

## Pre-launch verification (all before the single owner invocation)

- **Slot free**: `/tmp/elfin_humble_sim.pid` absent; no owned pid state; no second
  Gazebo stack started. No `pgrep`/`pkill`/`kill`/process-signaling command was used
  at any point in GEN7 (the GEN6 failure mode).
- **Frozen inputs**: all 2,335 files in `campaign.json` re-hashed against disk —
  0 missing, 0 mismatch — matching `prelaunch_identity.json` (04:07:28,
  frozen_count 2335, mismatch [], residuals [], pidfile absent) and
  `../evidence_repair/unchanged_product_identity.json` (2,275 product sources,
  mismatch [], offline-script changes enumerated) plus
  `../evidence_repair/install_identity.json` (273 install checks passed, native3 +
  observer + three mapped control libraries verified).
- **Control** at `state: run`; campaign-bound identity `final-qualification-gen7-seed2`.
- **No rebuild, no test rerun**: the 639-test offline suite (engineering 67ebb75f),
  install 273, and identity evidence are reused as frozen inputs per plan; the
  product/tools/config/tests/install/thresholds were not modified by this evaluator.

## Owner invocation (single)

Exactly one invocation, in the background with durable own output:

```
python3 scripts/production/qualification_campaign.py \
  --contract <A>/campaign.json --control <A>/control.json \
  --output <A>/owner --result-json <A>/owner_result.json   # console -> <A>/owner-console.log
```

- `owner_result.json` / `owner/result.json`: contract sha256
  `aa5b189838effeef65da9da056e8bd61fa34f882f0dc9a3b0e686626d04a25aa`; **verdict
  PASS, scope `serial_case_ownership`, reason `DECLARED_CASES_FINISHED`**.
- Case `additional-seed2`: driver pid 1766785, `signals_sent: 0`, driver exit code 1
  (owned client exit, not signaled), classification **`bounded_sequence_stop`**,
  stop_classification **`observation_insufficient`**, product_outcome **`INCOMPLETE`**,
  **completed_boxes 1**.
- **Owner PASS means the declared finite case list finished — it is not a physical
  full, capacity, or global-migration pass.**

## Case capacity-2 — reached counts, type/order, stop, missing

- Workload: frozen `workload-2` (cap 30; 5 box types × 6: inch20, standard, inch28,
  large, carryon; random_seed 2; spawner/eval-only sequence unchanged).
- **Completed: 1 of 30 declared.** Box 1 `pickup_box_0001_inch20` (type inch20, first
  in spawn order), plan digest `e23028286f765f2f…`, association = unique execution
  directory with exact 16-char plan prefix, 15 post-release pose files
  (EXECUTING:5 → COMPLETE:5 → COMPLETE:6). First stack: none (single floor
  placement; no second-level support exists in this sample).
- **Box 2 (standard) attempted, not executed**: driver stop
  `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` → `observation_insufficient`. Two
  complete observation failure rings retained (`driver/observer_failure`,
  `driver/observer_box2`). This is a **qualifying finite sequence stop, not product
  capacity success**; physical ULD full is not established and not claimed.
- **Missing: `[]`; capture_complete=true; replay_possible=true;
  residuals_after=[]**; teardown exit 0 (owned stop, `stop_sim: owned process group
  1766871 stopped; no global fallback`).
- Bounds: case wall 364.55 s ≤ 27600 s whole-case bound; driver 330.74 s ≤ 27000 s
  existing-driver bound. No motion parameter changed.

### Data and capture

- `metrics/summary.json`: capture_complete true, errors []; joints 33,472 samples,
  FJT feedback 2,880, gpu 65 / disk 33 / resources 325 records; 3 mapped control
  libraries live-hash-matched (libgz_hardware_plugins,
  libign_ros2_control-system, libjoint_command_capture_core).
- Full-session sensor window preserved: 334.33 s, 19,802 messages (RGB/depth raw +
  preprocessed, TF, /clock, observer receipts/validity, observation status,
  self-mask, suction domain).
- Failure-ring buffers: `observer_failure` 10.006 s pre-trigger / ~10.2 s post,
  127.9 MB, dropped 0; `observer_box2` 10.005 s pre / ~27.3 s post, 303.9 MB,
  dropped 0 (ring-summary flags as written by the runner). **The authoritative
  failure-window audit (below) overrides any implication that these ring flags
  satisfy the required-topic pre-failure window for the stop.**
- Reference audit (`reference_audit.json`): **complete=true, verdict=PASS**, reasons
  []; 46 raw files checked; process_exit_code 0; contact evidence **observed**
  143,900 messages ≥ minimum 1, and `proves_collision_freedom: false` (stated by the
  audit itself).
- Reference recorder (`reference/summary.json`): capture_complete true, error "",
  owner stop (`requested_stop: true`); 143,900 messages / 119.03 MB received;
  40 pose samples at configured 10.0 s period (max observed gap within the frozen
  14 s audit bound); 5 contact phase-pairs for box 1 with per-file sha256 examples
  (WAIT_RELEASE → VALIDATING_RELEASED → EXECUTING → COMPLETE); tail ring eviction
  only, no metadata cutoff.

## T2 failure-window qualification — BLOCKED / INCOMPLETE (reviews 04:18 ruling)

The concurrent reviews/codex read-only audit (Post before 04:18 + Review 04:18,
delivered while this case ran; root analysis
`../root_timing_analysis/seed2_failure_window.json`) measured the actual
failure-window coverage of this case:

- Failure bracket (sim): **305.85–305.86 s** (box2_prepare refused,
  `TimeoutError:COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` after 30.002 s).
- Sensor-bag required topics (`/camera/color/image_raw`,
  `/camera/depth/image_raw`, `/camera/depth/camera_info`, `/joint_states`, `/tf`)
  all start at ~318.67–318.74 s sim — **~12.8 s AFTER the failure** — so the
  required **≥10 s pre-failure window is absent on every required topic**
  (post-failure coverage ~28 s ≥ 5 s is present). `coverage_pass: false`;
  `insufficient` lists all five required topics.
- Therefore **final T2 qualification is blocked/incomplete**, even though the
  case's original flags are preserved unchanged: `capture_complete=true`,
  `missing=[]`, `residuals_after=[]`, reference audit complete PASS, and the
  owner verdict PASS (`DECLARED_CASES_FINISHED`). Both facts stand side by side;
  neither overwrites the other.
- Same audit, reused GEN6 long-run windows: seed0 failure bracket 798.71–798.72 s
  vs bag start 811.606 s; seed1 308.59–308.60 s vs bag start 321.424 s (512 MiB
  ring retains only ~15.4 s after the 25 s stationary hold). **Reused GEN6
  seed0/1 T2 windows are NOT labeled complete**; their product stop/count/CDR
  conclusions remain scoped direct observations and the seed1 reference-only
  rejudgment remains valid.
- Disposition per reviews: no extra run, no source repair, frozen live artifacts
  untouched; root holds a focused capture-only offline/native synthetic repair
  plan and will repair snapshot timing and qualify capture separately after
  evaluator freeze release.

## Timing report (frozen tool, original command retained)

`scripts/production/run.sh python3 scripts/production/timing_report.py --run
<A>/capacity-2 --output <A>/timing-capacity-2.json` → exit 0, stdout
`{"coverage": "complete", "missing": []}` (log: `timing-capacity-2.log`; a first
direct-python3 attempt failed on missing rclpy with no output written and is
retained as `timing-capacity-2.env-miss.log`).

- Preparation (box 1, separated): whole_preparation 31.695 s — bound_candidate
  18.158 s (17), placement_candidates 2.024 s, atlas_augmentation 1.001 s,
  contact_proposal 0.973 s (18), contact_quality 0.230 s (9),
  bound_placement_admission 0.069 s (17), latest_map finalization ~0.49 s.
- Native planner: carry_connection 8.740 s, align_connection 0.244 s, local_paths
  0.274 s, whole_chain_certification 1.156 s, time_parameterization 0.161 s,
  successful_path_lookup ~0.000 s. 19 native boundary records with request/response
  CDR + host times preserved.
- Execution (the 1 completed plan): 7 motions; planned 94.074 s vs actual host
  94.481 s (ratio 1.00433; per-motion 1.00105–1.04199; FJT join unique temporal and
  joint names; 9 FJT goals). Stage boundaries: execute legs 14.814/9.375/9.336/
  78.674/10.394/13.200 s; confirm_attachment 0.522 s; VACUUM_EFFECT_PENDING 5.093 s
  (host) / 4.481 s (ros); validate_attached_suffix 4.851 s; confirm_release 0.520 s;
  RELEASE_EFFECT_PENDING 2.071 s (host) / 1.661 s (ros);
  apply_release_and_validate_retreat 6.010 s.
- Joint travel (rad): J1 12.996, J2 4.594, J3 4.877, J4 5.919, J5 13.151, J6 20.781.
- Host ledger: wall 364.552 s, covered union 339.753 s, overlap 0, **unassigned
  24.798 s named as unassigned wall** by the report's own accounting.

## Scoped reuse (explicit; nothing rerun)

- **GEN6 CP0/CP1/CP3/CP4/CP5/CP6** reused with their original identities and
  evidence pointers (`../claude_g6/CP*.md`); **CP2** is now 639 exact parents +
  153 subtests, 0 fail/error/skip (engineering 67ebb75f offline suite — not rerun
  here); **CP4 global frame-27 debt remains**.
- **Rehearsal**: GEN6 CP5 startup evidence identity-reused (STARTUP_READY 32.788 s);
  new rehearsals 0. Startup this run independently admitted via
  `STARTUP_CONTROLLER_PROBE_VERIFIED` (controller_manager responded, attempt 1).
- **Three-box**: GEN6 fresh-world 3/3 THREE_BOX_PASS + reference audit PASS reused;
  no fresh three-box because no producer/product path changed.
- **seed0**: GEN6 result reused as-is (2 completions then standard SEARCH_INCOMPLETE
  stop with complete capture); never rerun.
- **seed1**: original capture-failed verdict stands; the separately named new
  reference scope rejudgment (recorded in `../evidence_repair/summary.json`)
  passes from the 35 original raw files: complete=true, verdict=PASS,
  completed_boxes=[], **contacts not_evaluated — 0 observed vs minimum 1, reason
  execution_stage_not_reached — which is NOT collision freedom**
  (`proves_collision_freedom: false`; classification
  `v2_empty_contact_minimum_sample_before_execution`). No live retry of seed1.
- **GEN6 seed2 attempt 1** remains preserved at `../claude_g6/capacity-2`
  (engineering_preempted / administrative_protocol_violation). This run is the one
  explicitly authorized additional attempt with distinct revision and verdict; no
  splice or rename was performed or is possible (`splice_allowed: false`).

## History and signal-timeline correction (preserved)

Reviews' 03:26 terminal ruling (seed1 capture-contract defect; no seed2, no retry)
preceded the GEN6 evaluator's erroneous seed2 launch at 03:29:57. Corrected signal
timeline, per the authoritative records: **first evaluator signal 03:30:37; root's
enforcing stop 03:30:45** (authoritative `engineering_stop.json`). The "03:30:24"
evaluator-signal timestamp printed in GEN6 `STOP_ACK.md` is unsupported by the
records and is **not** reproduced here. Root's 03:32 accounting stands: the case was
engineering_preempted after 16.4478937 s of product preparation; that attempt is
spent, not refundable, and cannot be spliced into this one.

## Not evaluated / not claimed

- **Final T2 failure-window qualification: blocked/incomplete** (reviews 04:18;
  pre-failure window absent on all required topics — see dedicated section).
  Raw capture flags remain as originally written.
- Floor utilization, measured support/gaps beyond the recorded contact stream, and
  per-layout physical analysis: **not_evaluated** here — root performs the physical
  layout / native-search detailed analysis separately on this immutable evidence;
  my archive preserves all inputs (reference layouts, settled-box admission,
  candidate outcomes, prepare trace with 11,132-candidate pinned-map batches).
- Physical ULD full / packing maximum: not established, not claimed.
- Any success rate, population reliability, or capacity gain: none claimed. The
  sequence is one finite measured sample (1 completed box, 30 declared, bounded
  observation stop).

## Closeout

- Artifacts: `artifact_inventory.json` (+ `.sha256`) covering the final A tree;
  owner logs, case manifests and raw data preserved exactly as written by the owner
  and simulator runner.
- No source/test/tool/install/config/threshold file was modified; only docs,
  evidence, and role-lifecycle records were created. No git commit made (root
  commits after close).
- StopAck: no further GEN7 action by this evaluator after the terminal Result — no
  rerun, no repair, no extra case, no second owner invocation, no process signaling.
- Amendment record: REPORT.md / summary.json / STOP_ACK.md were amended after the
  terminal Result (04:20) to incorporate the reviews 04:18 failure-window ruling,
  which landed while the case was running and was read at closure; the amendment
  is documentation-only. No frozen live artifact, owner output, or case data was
  modified.
