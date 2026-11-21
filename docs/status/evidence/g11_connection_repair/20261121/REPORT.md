# G11 connection repair: measured edge optimization, product pending

Tested product revision: `2ec2adb9dec8e15d441216e1e5ae19ef4bcd3822`. Parent PACKING-SEARCH-20261119, G11-CONNECTION generation2. All native work was isolated offline replay: no Gazebo, physical motion, full Prepare call or scored sample. G10 and earlier verdicts remain unchanged.

## Corrected diagnosis

The full original43 request/response census contradicts two proposed explanations. Most requests carry5s, not a uniform0.74s or2s; actual range is0.737091..5s. All43 exact model/snapshot/full-scene/start/goal/typed-constraint keys are unique, even without constraints; recurring box positions do not justify reusing a connection. See archived_connection_census.json and exact_key_check.json. Defaults are not effective runtime configuration, and semantic constraint comparison avoids CDR padding as a false identity discriminator.

Original results are17 CHECKED_GEOMETRIC_CONNECTION and26 DEADLINE. Instrument-only original-binary controls show scene initialization around0.026s after cold startup (~0.324s), while the planning pipeline can consume seconds beyond its reported planning duration. Example index1: pipeline8.60s, reported planning3.82s, budget5s, planner_code1, final DEADLINE. A successful index5 profile consumed pipeline4.51s plus explicit validation0.204s. These are new controlled observations, not exact historical time attribution. They establish unaccounted pipeline work; they do not uniquely isolate every internal library substage or explain historical stochastic outcomes.

## Final implementation and safety boundary

`snapshot_joint_path_node.cpp` tries the exact requested joint straight segment before general search. It uses the existing immutable private scene, full robot/attached payload, ACM, joint limits, path constraints, raw winding, original .01rad sampling, common state cap and steady deadline. A blocked direct interior clears the tentative path and falls through to the original OMPL planning pipeline with its original interpolation and optional smoothing. No timeout, edge allowance, candidate policy, map geometry, safety margin or caller changed. No cache or hidden retry was added. The final whole-chain and latest-map checks remain mandatory.

Raw native matrices, original inputs, rejected sources/binaries and build receipts/logs are also retained in raw_diagnostics.tar.gz, whose member paths are relative to this evidence root. Restore its members there before checking manifest.sha256 on a fresh checkout; frozen source restoration uses freeze/source_archive.json and its immutable G10 chain. The local raw files remain present; the archive avoids committing hundreds of duplicate CDRs.

Existing diagnostics_json adds initialization, endpoint, direct proposal, pipeline and output-check intervals/counters. `pipeline_reported_s` is a subset, not another disjoint duration. Library calls remain non-preemptible and may return late; final deadline checks reject every late result and clear its path. A configured budget is not a hard callback wall bound. These diagnostics expose that remaining limitation rather than hiding it.

Rejected exploratory changes are preserved: disabling optional smoothing gave matched original-success paths up to10.71x joint length; direct plugin-context ownership measured only~.005s context construction and added complexity without establishing its benefit. Both were removed from the final implementation. This avoids trading planning acceptance for long execution travel without measurement.

## Actual verification

| Verification | Observation |
|---|---|
| Final exact43-request replay, original allowances |21 valid,22 DEADLINE;19 valid direct proposals, maximum direct elapsed0.342533s |
| Matched original incomplete edges now valid |6: indices0,7,27,32,33,35 |
| Original successful edges not reproduced |2: indices2,28 now DEADLINE; retained as open comparison, not explained away |
| Independent final-path validation |All21 admitted paths pass original full-scene native validation and independent FK position-constraint checks; added obstacle rejects |
| Final native fixtures |12 tests pass; direct, midpoint-blocked detour, constraint, attachment, limits, identity and deadline behaviors |
| Extra actual native negatives |State cap returns STATE_CHECK_CAP at2 checks; nonfinite input and wrong model identity reject without paths |
| Final installed suite |684 passed,0 fail/error/skip;1 named optional historical transport fixture deselected/not_evaluated |
| Production build |15 packages,exit0,passed=true,concurrent_changes=[] |
| Install parity |286/286 pass; final replay connector and installed binary byte-identical |

Final path comparison is in final_path_comparison.json. It finds no complete four-edge archived aperture chain; individual accepted edges are not a plan. The two original successes now incomplete must remain visible. No repeated trials or live-load controls establish a success rate, population path-quality improvement or complete-route improvement. The direct path minimizes joint Euclidean length for its fixed endpoints, but that does not establish Cartesian sweep quality or whole-cycle time.

Full native ledger:215 actual C++ service calls (G1=144,G2=71), within lineage256 and G2 additional100. Recorded caller/service intervals sum507.319s; native node log spans total544.954s, plus bounded readiness/teardown, within1800s execution allowance. Each of three fixture matrices also invokes one actual production Python-port RPC outside its calls array. Earlier G1 count142 omitted two such calls; this report appends the correction without rewriting claimed plans. Fixture01 failed collection before service work due to pytest plugin autoload; preserved, then resolved with the established installed-test environment. All owned native processes exited. No scored retry occurred.

`identity_binding.json` proves original connector matches G10, final connector/source matches final replay, and the independent validator remains byte-identical to G10. Replay manifests recorded the then-current plan HEAD while final source was archived as dirty; the final source hash/binary hash, not that intermediate HEAD alone, bind these results to the later clean tested commit. Build source_after includes the pre-existing unrelated dirty inputs; frozen identity and source archives retain those exact bytes rather than asserting an entirely clean repository.

## Prevention ledger

| Observed case | Mechanism / corrective boundary | Enforced prevention and limit |
|---|---|---|
| G10 inferred0.74s from a narrow sample |Effective budget differs from default |Complete43 CDR census before budget policy; cannot measure unrecorded work |
|174 aperture IKs described as repeated connections |Box identity is weaker than query identity |Exact complete connection-key census; no cache introduced without actual reuse |
|G9 local and G10 connection incomplete |Native stage cost exceeds available decision allowance |Existing local diagnostics plus new disjoint connection intervals; never classify DEADLINE as unreachable |
|No-smoothing experiment |Second-order travel cost rose10.71x |Preserved path-length comparison and native blocked-direct/detour behavior test; finite replay cannot prove cycle performance |
|G1 native tally undercount |Fixture manifest omitted port-side RPC |215-call ledger indexes separate port CDRs; append correction, retain original result |

Closest owning documentation and behavioral tests changed with the implementation: planning README, architecture placement_prior boundary, native test_snapshot_joint_path_native.py. The existing regression-closure skill already requires effective receipts, full producer→consumer trace and second-order measurement; this report records where those rules catch the specific case instead of duplicating another policy layer.

## Decision and next verification

PASS_SCOPED_CONNECTION_REPAIR: measured finite edge benefit with original safety/budget semantics; not product acceptance. Remaining22 deadlines, two unreproduced successes, non-preemptible pipeline latency and full-route feasibility are explicit risks. Full Prepare, observed-only single cycle, original3, mixed capacity and deployment geometry remain not_evaluated/unresolved. No claim that the next live failure must occur later.

Dispatch a new immutable G11 generation: non-scored launch rehearsal, then one fresh-world coverage1 full cycle; only complete product and applicable capture pass permits fresh original3. Preserve every attempted native input/output and timing so remaining connection or scheduling failures can be replayed. No source/install/threshold/hash editing or scored retries by the evaluator. Exact commands, protected identities, resources and minimum sample rules are in the new G11 acceptance plan and contract.
