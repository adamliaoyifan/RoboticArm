# G snapshot provenance and single-token ownership

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-G-SNAPSHOT
- generation: 1
- depends_on: S3-SOURCE
- base_revision: 8463d859284710bbc42b60b18f07f3fc98f5b370

## Measured gap and deliverable

s3_g_snapshot/probe_before.json reproduces an actual accepted Store VALID record
with empty config_digest,and actual ComputePlacement request construction issuing
a second CURRENT acquire for first dense page. Scripted consumer transport and
actual ROS-free Store,not a live real-sensor failure. Repair these ownership gaps
before migrating prepare/execution to common ports. No fusion/input thresholds,
perception/model/margins/layout change. S3 overall stays open.

Existing GetCargoMapSummaryV2 gains optional request scene_revision and response
operation_source. Empty scene_revision preserves ordinary summary and retained
old-token reads. Nonempty requests qualified operation provenance:Store holds its
transaction lock,requires exact current full query identity plus valid lifecycle,
measured confirmed nonpending acquisition and matching original stamp. It binds
actual current snapshot revision plus last observation revision/stamp,configuration,
backend and lossless UUID. An old retained token still serves ordinary data but
cannot be qualified with newer lifecycle metadata. Query time never becomes age.
Missing/BUILDING/reset/pending source returns explicit refusal and unbound source.
No empty map or static prior becomes a declaration;G explicit-empty remains S4.

Configuration digest uses actual effective mapper descriptor/native grid/active
mask/log-odds values/ray cap,Store confirmation and validity policy,and explicit
node input frame/minimum_z_container/freshness configuration. Do not hash an
unused YAML parameter as if it configured fusion. Lifecycle preserves this digest
across observations/reset;new config requires new owner/epoch. Pure helper owns
canonical configuration/source construction;Store alone owns mutation and atomic
qualification. Mapping dependency points downward from perception,never reverse.
ComputePlacement dense pages all resume the original surface token,including
first page;no second CURRENT or topic fallback. Same identity and full volume
gates remain. Common reader/DTO/runtime wiring follow this unit,not certified here.

## Finite acceptance

One deterministic invocation per case/mode,0failures/errors/skips;all cases AND,
not reliability/SLA/hardware qualification. At least15new cases,each required row
has an actual sample or outcome not_evaluated:config order stability and changes
in grid/origin/fusion/ray cap/confirmation/input filter;positive source exactCDR;
unobserved/static source refusal;old token ordinary read vs qualified refusal;
unchanged-content reobserve preserves original acquisition;new config/reset cannot
reuse source;actual GetSummary ROS client sees typed bound source and refusal;
producer UUID zeros preserved;first dense page uses original token.

Source and installed run new tests plus existing test_cargo_map_query_service.py,
test_occupancy_map_lifecycle.py,test_occupancy_map_store.py,
test_placement_grid_g_snapshot_compute.py. Real ROS summary integration has its
own isolated175graph,explicit executor join/node/context teardown. No Gazebo.
Existing s3_source_wire/gate.py main793incl supplement source and installed each
runs against new generated closure,with explicit actual native receipts. Exact
argv/env/nodeids,Junit,current source/plan/dirty hashes retained in new directories.
Any optional suite missing input must be provisioned,not skipped. Installed origins
and bytes must match frozen pre/post source. Counts computed from Junit,each named
new matrix row covered;never infer from source-text matching.

Archive existing generated luggage_msgs+oldGetSummaryCDR before wire edit;hash
prefix and decode in isolated old-reader subprocess before/after rebuild. This
preserves historical readers without mixed runtime binaries. Build55all12packages
pass/zero concurrent changes,install checks allpass;current Owhole-chain later at
endS3 after runtime ports,not another positive sim run for metadata only.

## Evidence

| Boundary | T1 | Trigger | T2 | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| Config/Store source | input policy,query/lifecycle identity,stamp,reason | false admission/restamp/mismatch | exact source/update/config and raw result/Junit | one case | 4MiB/case | exact pytestnodeid |
| Query/consumer | token/fullidentity/page/request/result | identity/progress/refusal discrepancy | CDR/fixture/source snapshots | one case | 16MiB/case | retained argv |
| ROS source | graph/domain/requests/results/terminal | timeout/missing result/teardown | actual service CDR+fixture model+thread receipts | one fixture | 64MiB | native test command |
| Build/install | source/dirty/paths/timings | drift/build/import failure | logs/hashes/oldreader manifests | one build | 128MiB | build/check receipt |

Total finite2GiB+128MiB archivedprefix. No sensor dump. Preserve failed manifest
before repair/rerun;source drift/missing/truncation gives not_evaluated. Role note,
closest normative cargo_grid contract and owned commits. Final report explicitly
keeps common ports/ingress/Oregression/Gfull lifecycle/mixed sources/compact
policy/independent performance/real ULD outstanding.
