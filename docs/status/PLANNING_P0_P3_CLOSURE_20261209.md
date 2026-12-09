# Planning closure: run03 evidence and isolated optimization gates

Status: finite diagnostic/optimization campaign complete; P2 resource acceptance failed, so its product change is not promoted. No production default change or new simulation. Frozen plan
`f78604fc`, baseline `4c0af191`. Local evidence root:
`docs/status/evidence/planning_optimization_closure/20261209/`.

## P0: measured preparation cost

Run03 driver preparation is 631.917801 s. First incumbent is at22.593333 s,
last incumbent at154.179968 s. Post-first is609.324468 s; post-last is477.737834 s.
These are different windows. Eight incumbent events do not imply eight physically
meaningful layout improvements. Complete score vectors are retained in the JSON.
Layout-score changes occur at55.156s (gap/remaining-area terms),126.455s
(depth field12→11),154.180s (depth11→10, corner field true→false).
The other four replacements have exactly equal layout vectors; they must not
be counted as improved packing geometry. No physical gap or trajectory-duration
gain is inferred solely from an incumbent event.

| Exclusive wall category | Whole request s | After last incumbent s |
|---|---:|---:|
| Untimed interval |215.237414|211.295587|
| Bound-target prefilter |113.738335|109.657209|
| Scheduler accounting |43.675568|40.530133|
| Placement frontier |23.554611|23.111755|
| Frontier continuations |18.419072|18.419072|
| Bound placement admission |16.802229|16.079130|
| Connection |57.363956|14.645945|
| Candidate geometry |10.915423|10.111682|
| Certification |38.055158|9.107205|

Table is selected categories, not an exhaustive sum. Full partitions are in
`p0/result08.json`; all four windows close within1e-6 s. Accounting is part of
this same partition, never added again. All accounting intervals total49.495878 s.
Unique work backend wall is109.610102 s; it is a separate measurement boundary.

Nested thread-CPU subtraction has zero crossings and zero negative residuals.
Whole-preparation un-subtimed CPU is193.214486 s; prefilter105.192132 s;
scheduler-enforce40.660811 s; work-key22.450598 s. Client CPU is not native-node
CPU. The evidence supports a substantial client-side bottleneck, not a claim
that all untimed intervals are solver time or waiting.

The largest gap class is prefilter→scheduler140.492366 s, then
prefilter→candidate-geometry25.415207 s. Adjacent event names locate code regions;
they do not alone prove the function responsible. P1 profiles must bind the
actually imported installation before transferring these conclusions to source.

All adopted direct references resolve. Post-first609.324468s divides into
29.487785s earlier-incumbent direct work,2.571543s final-incumbent direct work,
32.554164s incomplete work,37.088590s other work,507.622387s management/accounting/
unattributed, and0s scoped explicit rejection. Exact closure error is0s.
These buckets describe producer ownership, not net benefit or wasted time. Post-last has0 s of newly produced final
or earlier incumbent direct dependencies,5.330667 s incomplete work,
20.101215 s other work,452.305952 s management/accounting/unattributed. Absence
of a direct path dependency does not prove useless work: screening and search
can contribute indirectly. Incomplete candidates remain unproven, not infeasible.

Verification: two independent deterministic outputs result07/result08 SHA256
`5262538bc2a1bb0ef927789c1248ba347c91325aa0d966ae273d4a0f4bb57574`;
8 focused interval/CPU/dependency behavior tests passed. Original trace hash and exact
boundaries are included in the output. No memory accounting redesign performed.

## Observation audit

Production surface reconstruction and release checker exactly reproduce280/475
at map1832 and176/475 at map1956. Same nominal pose, dimensions, top height
0.7771366015707706m and475-column footprint. There are142 lost matched columns
and38 gained columns, net104 lost. Of the142 lost,137 change occupied→free;
5 remain occupied but their top heights fall below tolerance.

This establishes a change in recorded map state, not a denominator or target-height
change. It does not establish which ray, mask, transform or physical motion caused
it. Raw ray/TF/mask causality remains unproven; no threshold relaxation or extra
view is justified by this recount. Artifact: `observation/surface_changes.json`,
SHA256 `4052dde364d0661fec795bfac53ded51acba073a02b2929e3f53882c6ef20d7c`.

## P1: accepted narrow implementation

`1af2c291` adds pure region classification, bypassing footprint/topology scores
when only layer/depth membership is consumed. Integrated as `f34aae9e` in
`/tmp/elfin-planning-closure`, branch `perf/planning-closure-g3-20261209`.
Primary installation unchanged. Integration21tests pass with ROS launch-plugin
autoload disabled; the first invocation hit unrelated plugin-driven collection
and missing `pickup_continuation_fixtures`, not a product test failure.

Three alternating source-pinned traversal pairs exactly match150ordered candidates,
150scores,165admissions and3complete batches. Median CPU9.463981→9.299303s,
a1.74% bounded-prefix improvement, not whole-preparation performance.
Only capture-time-dependent admission `replay_sha256` was excluded; actual inputs,
verdicts and order match. Fixture visit window1200s allows original raw-item bounds
to finish each batch, without changing product budgets. Native calls0.

32,455 cached classification results and ordered memberships also match in three
alternating rounds; this microbenchmark is not additive to traversal savings.
An interrupted411-binding profile loaded a stale installed preparation lacking
the source region index; its101s region cost cannot explain current-source run03.
Both installed and source hashes/diff are preserved. Failed setup and interrupted
profiles remain evidence, not valid performance samples.

Current indexed-source deeper diagnostic completed1,024bindings in34.064s
(cProfile-enabled callback wall, zero native calls, clean exit). Cumulative profile:
region11,208calls0.05005s; region-index2calls0.05074s; prefilter1,024calls6.194s
including1,531,904 overlap calls5.854s; full ranking27,431calls8.438s including
5,701 component calculations7.012s; solution-score1,023calls2.355s.
Nested profile values must not be summed or called exclusive threadCPU.
Run03 itself records17,636 prefilters,18,251 bound admissions,25,840 candidate
geometry calls,3,808 placement-frontier calls and220 frontier continuations.
Thus the recorded prefilter cost is supported by substantial workload volume;
region classification alone is no longer the dominant current-source mechanism.
The diagnostic source drain differs from native scheduling and is not a fullrun
counterfactual or an extrapolated speedup claim.

Measured prefilter follow-up `8f252355`, integrated as `b057e729`, reuses immutable
obstacle world AABB extents and computes each target extent once. The broad-phase
arithmetic and15-axis SAT, object/phase order, safety constants and rejection
records remain unchanged. No spatial-index or memory-accounting redesign.
Three alternating1,024-input replays match every complete result: median CPU
5.029715→2.878514s (42.8% less for this prefilter workload). Three complete-prefix
pairs match150candidates/150scores/165admissions/3batches:9.202309→8.880470s (3.5%).
These different measurement boundaries must not be added or interpreted as
whole-request improvement. Root integration50tests pass; child additionally
verified preparation and request-input reuse, with rotated/nextafter boundary
cached-versus-uncached controls. Artifacts: `p1/aabb_microbenchmark.json`,
`p1/aabb_traversal_acceptance.json`, `p1/integration_combined.log`.

## P3: full finite probe closed, replacement not supported

All131 original occurrences completed,13,866 attempted2mm IK increments. Native
nodes exited and released the exclusive slot before P2. Four pure controls and
three native controls passed. Original identity, scene, ACM, attachment, winding,
constraints and0.01rad dense passage validation retained. Original20-step cap was
corrected before native probing to320 after preflight found64–303 required steps.
Initial harness JSON serialization failure remains preserved separately.

| Original cohort | N | Passage validated | Segment collision | Segment constraint | No valid IK |
|---|---:|---:|---:|---:|---:|
| Failed edge1 |64|0|53|10|1|
| Successful edge1 |67|50|3|2|12|

All63 failed-cohort segment stops coincide with large raw joint jumps: minimum
3.139813rad, median3.914945rad, maximum4.571920rad. First failing step indices
are37–201 (median56, zero-based). Five successful-cohort segment stops also
have large jumps,3.139547–4.670960rad. Previous-q seeding does not enforce
continuous IK branch tracking in this backend. These results do not prove a
same-branch passage cannot exist; they show this finite construction did not
produce one for the64 failed occurrences. Correlated occurrences are not
independent reliability trials.

The probe stops at first failed segment. endpoint_legal=false means endpoint
not reached/evaluated, not endpoint infeasible; original outside endpoints have
separate archived validity. A direct-check failure may invoke native planner
fallback, whose output is deliberately not accepted by this probe. Consequently
`last_contact` from the full response cannot identify the initial direct-check
collision pair. No box-bottom attribution follows from this matrix.

Artifacts: `p3/summary.json`, percase original/stage CDRs and manifests.
P3 evidence/tool commit `b35fd225`, integrated as `d962e43d`; no product switch.
The capture-heavy probe wall time is not a production runtime benchmark.

## P2: matrix complete; resource gate failed, not promoted

All2116 calls (529original occurrences ×2seeds ×baseline/candidate) completed in
frozen A0/B0/B1/A1 order. All capture_complete, zero harness errors, all successful
outputs independently validated, zero baseline-success→candidate-failure pairs.
Seed0 occurrence65 changes deadline failure→success; this is finite evidence,
not a general success-rate claim. All8 native processes exited0 and stopped.

| Metric | Baseline A | Candidate B |
|---|---:|---:|
| Calls |1058|1058|
| Successful connections |784|785|
| Whole-shard wall s |1175.135428|1162.522665|
| Process-tree CPU s |1152.76|1140.23|
| Native elapsed s |969.752231|956.988790|
| Native pipeline s |924.097338|911.689418|
| Checked states |15471662|15495088|
| Sampled peak group RSS bytes |502038528|503775232|

Wall reduction1.073%, CPU reduction1.087%, native elapsed reduction1.316%.
These are bundled changes, not individual state-copy/FK/vector cost attribution.
Pipeline is nested in native elapsed, which is nested in whole-shard wall;
these numbers must not be added. Sampling100ms is not an exact continuous peak.
Foreign background activity was recorded and left untouched; two seeds do not
establish a robust general performance distribution.

Sampled peak increases1,736,704bytes (1.65625MiB,0.346%). Both seed comparisons
increase peak. Frozen nonincrease resource gate therefore fails. Do not promote
product commit `c2d5573c`; keep the isolated `perf/p2-validator-20261209` branch
for inspection. Small observed wall/CPU reduction does not override this gate.
No matrix reruns, budget changes or posthoc tolerance were used to claim a pass.

Controls:900same-state alternating fixed witnesses match fresh/full-update
reference across bounds, path constraint, collision and valid states. Corrected
baseline/candidate each15native controls pass. Original baseline stale analytic
zero-penetration assertion failure is preserved; its corrected test follows the
existing1mm policy with explicit0.5mm accepted/2mm rejected witnesses. Exporter
8tests pass and all529 ordered original request hashes match. Native matrices,
all historical-success losses, pair transitions, resource/load records, binary
hashes and tools are indexed in `p2/manifest.json`, `p2/matrix_summary.json`.

## P4 and final disposition

Retain current Atlas/opening topology. P3 covers edge1 only and cannot judge
inside→placement or return topology. Do not promote simple continuous-seed IK
or infer that enabling direct-check solves the64 cases. A later branch-continuity
experiment must distinguish staying on a branch, finding a different valid
passage, and proving no path; failures here prove none of the latter.

Accepted source changes are pure region classification (`f34aae9e`) and frozen
AABB extent reuse (`b057e729`) in `perf/planning-closure-g3-20261209`, isolated
worktree `/tmp/elfin-planning-closure`. Primary install and production defaults
are unchanged. Integration50product tests and12diagnostic tests pass; bounded
source traversal and native connection gates are not complete-operation or live
packing certification. No master merge or push is part of this closure.

Whole five-workload50x, whole-preparation speedup of the combined changes and
whole-chain success remain not_evaluated. Observation recount establishes map
state loss, but first-writer/ray/TF/mask causality remains unresolved. Heavy raw
inputs/responses remain local. No historical data was deleted and no other
agent's calibration/bag workload was stopped.
