# Seed2 box3 terminal audit

## Result and scope

The closed seed2 driver reports two completed boxes, then box3 `RuntimeError:PREPARE:SEARCH_INCOMPLETE` / `search_incomplete`. Box3 ended at the search deadline without a certified solution. Its request returned within the 1200 s nominal request budget. The dominant terminal work was candidate scene construction followed by geometry prefiltering, after floor native branches had failed. This is the measured seed2 path, not an attribution inherited from another seed's error name.

The run manifest is closed with `capture_complete=true`, `missing=[]`, `residuals_after=[]`; driver `replay_possible=true`. This audit does not deeply re-evaluate the first two boxes. Their manifest digests are `6047e375a27d43f9304c0a31914460a0861e00a105262eefafceb1a3eb873d73` and `4e6997cc65e732b011dff4525b7d0eba230fc231e88061acbc0cc9952b8ba234`. Box3 has `placed=null` and no Execute goal in the bounded stage records. Admission proposals are not executed placements.

Frozen product: `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`; original driver manifest SHA-256: `7a75ff8d375eeada5eaeb18655687a6115196b3aa2404012aa163aa82b60afa7`. All times below are host monotonic seconds. No simulation-clock subtraction, runtime endpoint call, product edit or performance experiment was performed.

## Budget ownership and stopping

Exactly one Prepare request, `observed-1795790351232741688`, carries `budget_s=1200` and `candidate_limit=32`.

| Boundary | Seconds |
|---|---:|
| Outer `box3_prepare` stage | 1199.462962 |
| Outer start → request | 3.073696 |
| Request → response | 1195.563707 |
| Response → outer end | 0.825560 |
| Request budget remaining at response | 4.436293 |
| Response self-reported elapsed | 1195.508925 |
| Request → search finish | 1195.133085 |
| Search finish → response | 0.430622 |

The trace records `preparation_budget=[1200,1200,"diagnostic_watchdog_not_latency_target"]`. Final search deadline is host time `6404024.387893008`; search finishes at `6404024.514533389`, 0.126640 s later, while remaining inside the overall request allowance. Source `prepare_node.py:155,448,482` defines a default 5 s certification reserve and establishes the total deadline; `preparation.py:117` / `planner.py:223` subtract that reserve from planning time. The observed boundary is consistent with that reserved search window. This audit has not independently established whether the default reserve parameter was overridden. Cooperative checks can finish a current operation after the search deadline; the small overrun is not attributed to a specific internal call without a narrower timer.

Final trace reason is `SEARCH_DEADLINE`, phase `upper`, `floor_search_incomplete=true`. Global slot/native/branch limits are 32/64/32; consumed values are **11/13/25**, remaining 21/51/7. These units differ from candidate proposals and service RPCs.

Floor phase lasted 189.451099 s. It records 25 failed trajectory branches: 23 `CARRY_CONNECTION_MISS` and 2 `ALIGN_CONNECTION_MISS`. There are 12 candidate-cap diagnostic rows and two `PHASE_BRANCH_CAP` rows; those are diagnostics, not additional consumed branches. With upper work present, `search_schedule.py:83–90` limits floor branches to `32-ceil(32/5)=25`. The phase-cap records, total consumption and immediate transition support floor credit exhaustion followed by upper search. Upper phase lasted 999.974018 s. All 13 native candidates belonged to floor depth region 1; neither upper region had a native attempt. Phase `upper` therefore does not mean upper native motion validation occurred.

There were **zero incumbent, certified-layout-score, improvement-start and certification-request records**. First-certificate time and improvement period are absent, not zero-duration successes. The half-remaining-time improvement policy was not entered. See `trace_detail.json` for exact phase boundaries and retained branch diagnostics.

## Candidate work and time unions

| Stage | Calls | Union inside request (s) | Union after last native boundary (s) |
|---|---:|---:|---:|
| Candidate scene materialization | 357 | 898.173229 | 867.828742 |
| Candidate geometry prefilter | 357 | 114.183115 | 110.653654 |
| Carry connection | 23 | 131.991914 | 0.000064 |
| Placement frontier | 1202 | 17.290868 | 17.285085 |
| Atlas augmentation | 13 | 10.075963 | 0 |
| Local paths | 13 | 6.945925 | 0 |
| Align connection | 14 | 5.415048 | 0 |

The 4,078 timing intervals cover a union of 1195.026237 s inside the 1195.563707 s request; overlap is 1188.298614 s and uncovered time 0.537470 s. Nested stages must not be added to their parent. `whole_preparation` itself covers 1191.521608 s.

The last native boundary precedes search finish by **999.974164 s**. Scene construction and prefilter unions cover 978.482395 s of that tail (97.85%); the interval unions cover the full tail. This is measured local preparation work rather than an unexplained wait on a missing RPC. `preparation.py:405–412` times `materialize_candidate(...)` and the following `endpoints.prefilter(...)` separately and sequentially. It does not justify assigning scene time to the prefilter algorithm or claiming a specific allocation/serialization/collision-algorithm hotspot. Upper-phase carry union is exactly zero; the 0.000064 s tail carry residue crosses the last-RPC/owner-return boundary.

Candidate accounting contains 587 branches: 230 admission refusals, 13 native candidates, **341 geometry-prefilter refusals**, and 3 time deferrals. It records 316 attempted positions of 1420 and 359 attempted poses of 3479. These are search-accounting identities, not the 11 charged placement slots. Nominal placement-attempt trace rows number 10, likewise not slot credits.

The outer prefilter has 354 completed metadata records: 341 `BOUND_PLACE_TARGET_COLLISION`, 13 `NO_PROVEN_TARGET_COLLISION`. All 341 collision records name phase `place_release` and object `joint-operation-placed:4e6997cc65e732b011dff4525b7d0eba230fc231e88061acbc0cc9952b8ba234`, the second completed digest. Three further prefilter calls end `CANDIDATE_SLICE_EXPIRED` with no completed prefilter metadata. The inner local layer has 13 records, all `NO_PROVEN_TARGET_COLLISION`, with native submitted. Do not add the two layers as independent candidate counts.

The source checks deadline after scene materialization and before/after prefilter handling (`preparation.py:405–438`). A rejected/deferred candidate does not consume native/placement credits, explaining substantial front-end work with only 13 native entries. This observation suggests scene construction before rejection is a measured cost center; it does not establish the correctness or speedup of a proposed optimization.

## Native and recovery boundaries

| Native service kind | Requests | Responses | Terminal receipts |
|---|---:|---:|---:|
| Local | 13 | 13 | 13 |
| Connection | 34 | 34 | 0 |
| Aperture IK | 1986 | 1986 | 1986 |
| Atlas IK | 44 | 44 | 44 |
| Certification | 0 | 0 | 0 |

All native request/response counts balance and `outstanding_rpc_at_response=[]`. Connection uses its request/response boundaries here and has no separate terminal receipt. All 13 local terminal reasons are `LOCAL_PATHS_VALID`; the later 23 carry misses and 2 align misses prevent certification. RPC counts, the 25 trajectory branches and 13 native credits describe different units. Finite misses do not prove unreachable poses or physical fullness.

After the response, an independent pickup recovery allowance of 1200 s opens 0.014491 s later. Actual recovery consumes only **0.811069 s**. Four action goals match all four initial unresolved query IDs in order, under the same task/domain/request; all four return `NO_DECISION_RELEVANT_VIEW_GAP:NO_LOCALIZED_MISSING_MEASUREMENT`, status 6, `submitted=false`, `dispatched_motions=0`. Missing-depth/outside-image/excluded-region counts are all zero. No context-unavailable/TTL refusal occurs. The final remaining recovery allowance is 1199.195860 s; termination follows exhaustion of these four unsuccessful queued queries, not recovery timeout or its four-motion limit.

Recovery action union is 0.725245 s, nested owner preparation 0.526665 s and retained acquisition RPC union 0.431919 s; their combined union remains 0.725245 s. These durations must not be summed. There is one initial Detect and no pickup continuation/reprepare or box3 Execute. Four physical query signatures are recorded. Acquisition CDR has three raw SHA variants; this minimal audit does not establish full decoded-view equivalence or claim acquisition reuse savings.

Search-quality evidence reports 28 proposals (24 accepted and 4 `CONTACT_CENTRE_SEARCH_INCOMPLETE`), 3510 centres checked, 12 complete quality batches, zero incomplete batches, and 24 accepted/zero refused quality contacts. `observation_deficiency=NOT_ESTABLISHED`. These facts do not prove absence of every possible observation deficiency, nor that unexplored poses are infeasible.

## Reproduction and retained attempts

`capture_terminal.py` selects only box3's closed outer-stage driver records and journal window, keeps root terminal metadata, verifies payload SHA/size, and stores each unique raw payload once. The package holds 37 driver rows, 6995 journal rows and 418 unique payloads in a 1,154,340-byte ZIP; it does not copy the entire campaign journal. Input/source hashes and exact protected-source bindings are in `capture.json`, `capture_provenance.json`, `reuse_provenance.json` and attempt records.

From any directory, run `bash /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed2_terminal/reproduce.sh NEW_SUFFIX`. The frozen `run.sh` only loads the recorded Python/message environment; the scripts deserialize archives and create no ROS nodes or runtime requests. Use a new suffix because outputs are exclusive-create. Primary `result.json` and `trace_detail.json` independently reproduce byte-for-byte. `verify_terminal.py` validates captured object/source hashes and accounting invariants; `verification.json` records the pass.

One initial invocation failed before analysis because a relative script path was resolved after `run.sh` changed into the frozen workspace. Its command, error and input hashes are retained in `invocation_failure_01.json`; the unchanged analysis then ran with an absolute path. No scored rerun occurred. Four computational analysis runs (two scripts, each original/reproduction) passed. No reliability, hardware result, physical maximum or absence of geometric capacity is claimed.
