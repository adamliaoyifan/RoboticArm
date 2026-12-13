# Demand-driven preparation implementation

- base_revision: 26cd9d246256b6bde52201ecbc4886694c0534d6
- plan_revision: be1fd094
- worktree: /tmp/elfin-planning-demand
- production_default_changed: false

## Identity stage

Opt-in search_identity_reuse gives snapshots and actual local checker scenes semantic digests. Collision-object subtrees are byte-compared; mutable messages are not memoized by object identity. Phase query identity and witness keys share the actual payload-stripped scene digest. All checker message fields and native validation remain unchanged. New keys use explicit v2 namespaces and remain request-local.

Installed behavioral controls: identity/CDR roundtrip, map/scene/surface/obstacle invalidation, mutable message changes, both phase query field parity, shared calls and original session rules. Test bootstrap failures (missing fixture path, auto-loaded launch plugin importing unrelated tests) preserved; isolated test copies with plugin autoload disabled resolve wiring only. The subsequent frozen matrices below supersede this initial test-only status.

## Remaining

Implementation and two paired matrices are complete. Acceptance remains open: valid certification counts regress and the120s target is unmet. Native STEP4 and simulation remain gated.

## Candidate and resource stage

`candidate_expansion=demand` distributes exact family rows through one resumable producer, instead of replaying the same frontier groups for every binding consumer. Keys include geometry, contact receipt, region and compact support/orientation inputs. Original per-position opportunity remains. Completed families suppress duplicates only; interrupted producers and capacity overflow retain fallback coverage. Region producers use their already-ranked member order. No speculative infeasibility or unproved region pruning was added.

`contact_quality_reuse` is independent and only reuses complete receipts on an explicitly retained immutable observation. Model, detection, sample/policy/retention identity, exact numeric queries and refinement settings participate; live-service results and incomplete responses are not reused. Hits retain original query IDs and log consumer aliases. Grasp-independent priority scoring and contact geometry reuse already present in the baseline are preserved.

EventMemory skips rebuilding an unchanged wholly tracked graph. Untracked mutable graphs still poll; no blind periodic resource-check interval is introduced. The new experiment YAML sets 2GiB and opt-in flags; production defaults stay reference/1GiB. Installed focused controls:39 identity/session +27 candidate/contact/memory controls passed. Resource fast-path benefit is not yet measured.

## Frozen first matrix (2be84f89)

All six preparations finished with a certified selected plan. A is 26cd9d24;
B is 2be84f89. Both use 2GiB request accounting, identical native binaries,
unchanged quotas and the existing improvement window. One frozen scene, seeds
0/1/2; no simulated execution or multi-box reliability claim.

| Seed | A preparation s | B preparation s | A valid certificates | B valid certificates |
|---|---:|---:|---:|---:|
| 0 | 416.660 | 353.998 | 29 | 26 |
| 1 | 464.413 | 320.840 | 26 | 27 |
| 2 | 443.920 | 389.108 | 31 | 26 |

Median 443.920 -> 353.998s (-20.3%). Final eight-dimensional layout keys,
occupied geometry and face metrics match in all pairs. Acceptance FAILED:
certification-count non-regression fails on seeds 0/2 and <=120s is unmet.
No promotion or STEP4 native algorithm testing follows this failed gate.

Native response audit: seed0 A has two carry collisions; B has one, but only
27 actual certification work results versus 31. Seed2 A has zero native
invalid responses; B has five carry collisions against occupancy voxels
101/150/277. Seed1 A has four carry collisions and one 5s certification budget
expiration; B has five carry collisions. Incomplete results are not infeasible
placements. Differences are from distinct searched paths/work; these are not
fixed-witness validator comparisons. Fewer native calls and failed witnesses
must be distinguished; causality of changed path selection remains open.

Evidence: `/tmp/elfin-planning-demand/docs/status/evidence/planning_demand/20261210/`:
`matrix_result.json`, `invalid_certification_work.json`,
`certification_leg_failures.json`, six complete raw boundary archives.

## Evidence-based second revision

First B seed1 spends 26.49s in candidate interning and 18.05s computing keys.
The 512-entry family pool falls back 6,406 times; 638 complete contact batches
are shared but 999 still evaluated. The second revision stores immutable
semantic collision-object digests rather than repeating full canonical text.
A 12-scene component probe preserves equality partitions and reduces local
identity processing from about 1.9s to 0.62s; this is not preparation speedup.
Bounded group/contact cache capacities become explicit configuration (4096
entries in the experimental profile), with coverage-preserving overflow and
unchanged total work quotas. The request memory cap still applies.

Cached contact receipts now reject nonfinite deadlines and recheck cancellation
and expiry after key construction. These fixes have controlled-clock tests;
no such invalid-deadline failure was observed in the timed matrix.
Installed focused second-revision controls: 80 passed. A new frozen matrix is
required; prior failed results remain authoritative for their revision.

## Final second matrix (0bb39929; 2026-12-10)

All six units completed and stopped their owned native nodes. Source/install
inventories were unchanged from freeze through completion. Both failed matrices
remain preserved. Second-generation evidence is
`docs/status/evidence/planning_demand_v2/20261210/` in
`/tmp/elfin-planning-demand-v2`; its `manifest.json` binds the full input,
configuration, binaries, results and regression evidence. Execution was never
authorized by these offline experiments.

| Seed | A s | B s | A valid certificates | B valid certificates | A RSS MiB | B RSS MiB |
|---|---:|---:|---:|---:|---:|---:|
| 0 | 472.113 | 311.099 | 28 | 25 | 1422.5 | 1269.6 |
| 1 | 363.859 | 311.910 | 28 | 27 | 1324.0 | 1349.4 |
| 2 | 459.914 | 346.075 | 27 | 26 | 1341.4 | 1295.2 |

Median459.914→311.910s, -32.18%,1.475x. All six selected plans are certified;
all three final8D score/occupied geometry/face comparisons match. All runs stop
at BRANCHES_CAP, not geometric infeasibility or container capacity. The selected
plan success AND is6/6 on these fixed preparations, not a measured success rate.
Valid-certification-count non-regression fails on all three pairs;120s fails.
Peak simultaneous process RSS increases25.4MiB on seed1, decreases on0/2;
2GiB is the separate request accounting cap, not a process RSS cap.

Raw certification audit: A has two native carry collision refusals on each
seed; B has2/4/2. B actual certification results are27/31/28, A30/30/29.
The count differences therefore combine unsubmitted certification work and
invalid searched paths. Local-phase incomplete and quota stops are preserved;
none are relabelled as infeasible placements. This does not establish a changed
fixed-witness collision verdict. Native binaries and validation parameters are
identical. The changed candidate/search sequence and resulting native witnesses
need a paired causal investigation before promoting this policy.

A further scope limitation is explicit: ALL six runs emit
`ATLAS_REFUSED_ONLINE_IK:ValueError:ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH`.
The frozen replay URDF controller path does not satisfy the resource-resolver
path identity contract (`luggage_description/atlas_model_identity.py`). Both
sides fall back to online IK. This is an A/B comparison under that shared
fallback, not validation of a production profile with qualified Atlas enabled.
No path-check bypass or asset rewrite was made to hide it.

## Remaining costs and supported conclusions

Second-generation seed1 (timings are stage totals, not additive percentages):

| Stage | Visits | Wall s | Mean per visit s |
|---|---:|---:|---:|
| candidate intern | 33 | 23.964 | 0.7262 |
| work key compute | 551 | 14.228 | 0.02582 |
| frontier advance | 16,145 | 15.827 | 0.000980 |
| compact advance | 29,224 | 7.980 | 0.000273 |
| contact quality | 1,824 | 7.244 | 0.003972 |
| connection | 175 | 111.034 | 0.6345 |
| certification | 32 | 71.930 | 2.2478 |

Actual quality evaluations976, shared848; family groups2730, shared accesses8172,
completed2327, capacity fallback0. Iterator visits are not unique positions or
RPCs. Accounting total union5.990s, with1.669s overlapping native-stage union.
Exclusive closure:214.056s native/RPC stage union +4.321s accounting outside
that union +93.533s other client/wait =311.910s; closure error0.
Even eliminating all other client/accounting work leaves214.056s on this fixed
trace. Eliminating only the native/RPC union bounds speedup at3.19x. Neither
bound predicts a future changed workload or physical box cycle.

The local cache saturation and repeated expanded scene text have been reduced;
there is no demonstrated120s or50x result. Memory fast-path controls pass but
real traces still mutate frequently, so no isolated accounting speedup claim.

## Verification and delivery

- Isolated colcon build succeeds;80 focused installed behavioral controls pass.
- Broad installed-package imports: A3276 pass; B3289 pass. Both have the same20
  pre-existing failures,366 skips,157 subtests. Zero newly failing IDs after
  removing only worktree path prefixes. Harness collection failures from missing
  test/script import paths are retained separately and corrected without product
  changes. The whole repository is NOT claimed green.
- Production switches remain off. Experimental YAML:
  `src/luggage_planning/config/planning_demand_experiment.yaml`.
  `search_identity_reuse`, `candidate_expansion=demand`,
  `contact_quality_reuse` are independent of pipeline dedup/prefetch.
  Bounded cache capacities are configurable; overflow retains original coverage.
- Commits: be1fd094 plan;584faedb identities;2be84f89 groups/contact/accounting;
  0bb39929 subtree digests/capacity/deadline correction.
- Native STEP4 comparisons are not run after the failed upstream quality gate.
  Multi-box frozen inputs and observation closure remain external prerequisites;
  no Gazebo, motion-cycle, packing-capacity or production-default claim.
