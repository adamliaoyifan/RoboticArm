# Demand-driven preparation implementation

- base_revision: 26cd9d246256b6bde52201ecbc4886694c0534d6
- plan_revision: be1fd094
- worktree: /tmp/elfin-planning-demand
- production_default_changed: false

## Identity stage

Opt-in search_identity_reuse gives snapshots and actual local checker scenes semantic digests. Collision-object subtrees are byte-compared; mutable messages are not memoized by object identity. Phase query identity and witness keys share the actual payload-stripped scene digest. All checker message fields and native validation remain unchanged. New keys use explicit v2 namespaces and remain request-local.

Installed behavioral controls: identity/CDR roundtrip, map/scene/surface/obstacle invalidation, mutable message changes, both phase query field parity, shared calls and original session rules. Test bootstrap failures (missing fixture path, auto-loaded launch plugin importing unrelated tests) preserved; isolated test copies with plugin autoload disabled resolve wiring only. No timed replay or speed claim yet.

## Remaining

Demand group ownership, contact sharing, unchanged-resource checks and paired timing gates remain in progress. No simulation or production promotion.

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
