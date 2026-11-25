# Recovery generation failure review

Product0015e996: coverage1 FULL_CYCLE_PASS; original3 completed2/3, third carry reached release but physical confirmation failed. Capacity not started. Historical verdicts retained; this is no scored retry.

## Observed failure

Third native detach attempted9 read-only world state requests within9s. No baseline snapshot, no detach_submit and no injection event. The physical command was not sent by this helper; ownership correctly stayed held. Exact response: RIGID_DETACH_UNCONFIRMED:RECONCILIATION_DEADLINE. Firstfive native operations had baseline reads around0.204s with87–105KB serialized states. Nine server Host-unreachable errors coincide with the failed interval; historical server logs lack request/endpoint IDs, so those lines alone do not establish cause.

Separate capture: final GetSnapshot(max_age_ms1000,allow_stale=false) returned STALE. Planning's freshness policy was incorrectly reused by diagnostic-only capture. Run sensor failure window passed unchanged10s pre/5s post/1s gap. Root capture complete; driver map capture incomplete; parent gate remains BLOCKED.

## Controlled transport evidence

`transport_control/attempt01`: native installed transport11.4.2, empty-request SerializedStepMap service, no Gazebo/sensors. Fresh clients0–363 succeeded. Client364 exhausted9 requests; all9 receiver callbacks ran and all9 response sends failed Host-unreachable. One following persistent client completed1000 requests.88.24s total. This is finite mechanism coverage, not a reliability claim.

`transport_control/reuse01`: test-only bind interposer forces response endpoint reuse; first client passes, second client at same address/different UUID fails9 requests, fresh-address client and persistent1000 succeed. Production never uses that interposer. Source-established mechanism: NodeShared::RecvSrvRequest caches response connections by sender address, while messages route by receiver UUID (upstream ignition-transport11_11.4.2 NodeShared.cc lines714–739). Reused address/changed identity is an isolated native counterexample. Its applicability to the exact archived live failure is an inference because historic client endpoints were not recorded; sensor congestion is not established.

## Implemented repair and scope

Physical adapter owns one native worker for the spawner lifetime. Commands remain serialized with original per-command budgets and per-entity evidence/identity fences. Worker cannot restart or replay after timeout, bad response, explicit refusal or exit. Teardown closes/reaps it. Four native attach/detach commands share one response address/UUID and one PID; precisely two injections/two detach publications confirmed in the synthetic entity peer. This fixes this owner's repeated endpoint recreation, not all ignition clients in the world.

Diagnostic map API captures identity-valid stale raw pages and returns only an evidence receipt (age/stale/counts); normal capture still rejects the same stale lease. No unknown clearing, margins, safety or timeout changes.

## Verification and failed attempts

161 focused Python tests;9 native attachment controls (8 historical+1 persistent lifecycle);1 actual O owner control passed. Native O test preserves two strict stale planning refusals surrounding diagnostic reads. Initial Python collection failed due missing test-only import paths; corrected runner passes. Initial native recorder fixture passed a ROS message to bytes sink; retained native_map01, corrected serialization passes native_map02. Standalone pkg-config compile failed because installed gazebo.pc has malformed protobuf version entry; CMake qualification passes. No failed scored run was retried.

Post-freeze verification of old isolated generation exit0. Independent review is not claimed: user authorized Codex eng/reviews/test ownership.
