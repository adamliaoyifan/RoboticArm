# Frozen G7 seed0 fourth-box terminal comparison

This is a read-only extraction of the existing seed0 terminal case. No new
native RPC, ROS node, simulation, score, or candidate judgment was run.
Frozen product revision: `a876aff658416524b6d6091e62be8cbb4c6b6faa`, clean.
The authoritative terminal response is `seed0/driver/0643_prepare_response.cdr`,
SHA256 `f5ba07c0dc69b3bade11c0e6c6e01ddfc03d497ff52f4aab8b9313f50aa9e9be`.
Request: `observed-1795719072983757094`. Three preceding boxes completed.

## Direct terminal observations

| Stage / unit | Frozen G7 seed0 fourth box |
|---|---:|
| Retained poses / attempted / unattempted | 971 / 325 / 646 |
| Retained positions / attempted / unattempted | 368 / 190 / 178 |
| Bound branches | 1,107 |
| Admission refused / native candidate / admitted but not materialized | 1,062 / 44 / 1 |
| Admission reasons: outside hull / unknown volume / occupied volume / insufficient support | 572 / 48 / 422 / 20 |
| Scheduled floor / upper candidates | 29 / 15 |
| Native Atlas IK requests | 116, all `NO_VALID_IK` |
| Native local requests | 44, all complete `NO_PLACE_LOCAL_BRANCH` |
| Local successful place branches | 0 |
| Connection calls / certification witnesses | 0 / 0, stages not reached |

Final preparation outcome is `SEARCH_INCOMPLETE`, with scheduler terminal reason
**`SLOTS_CAP`**, phase `floor_continuation`, and `floor_search_incomplete=true`.
Slot/native/connection-branch limits are 32/64/32; consumed counts are 32/44/0;
remaining counts are 0/20/32. The 1200-second preparation watchdog did not expire.
There were no outstanding RPCs at response. `preparation_search_evidence`
reports `furthest_stage=NATIVE_CANDIDATE`, and observation deficiency remains
`NOT_ESTABLISHED`. The retained accounting explicitly says untried is not
unreachable; neither this stop nor the exhausted slot quota proves capacity.

The archive contains three different whole-preparation time boundaries and
separate native caller/service boundaries:

| Measurement | Seconds |
|---|---:|
| Driver `box4_prepare` stage | 175.748022 |
| Response `elapsed_s` | 171.848667 |
| Trace `root:whole_preparation` | 168.624457 |
| 44 `candidate_scenes` intervals, sum | 75.876353 |
| 44 `atlas_augmentation` intervals, sum | 11.406107 |
| 44 `native_planner:local_paths` caller intervals, sum | 34.651835 |
| 44 local service `elapsed_s`, sum | 23.790220 |

Each local request had a 2-second budget; service elapsed range was
0.467392–0.670954 seconds. Caller intervals include work outside the native
service timer. Stage sums are descriptive; nested scopes must not be summed
again as independent total time. These recorded diagnostic timings are not a
clean paired performance experiment, and 23.79 seconds is not the total
preparation cost potentially affected by earlier filtering.

## Existing fixed-target geometry evidence

The prior `placement_feasibility/20261127` study established the following for
these exact 44 requests. This extraction verifies every original local request
and response's compressed/decompressed SHA, identity, diagnostics, and candidate
join; it reuses the study's geometry calculations rather than re-running them.

- All 44 actual conservative payload envelopes overlap a retained placed-box
  collision model at the specified release target. All implicated ACM entries
  disallow this collision. SAT projection overlaps range from 14.480406 to
  56.456956 mm; these are not FCL penetration depths or physical measurements.
- The 29 floor requests also have envelope overlap at entry. Their native place
  entry branches fail. The 15 upper requests reach place contact search, whose
  path fails with collision evidence. Collision samples can additionally include
  rejected pick seeds and entry seeds; the sample-phase histogram must not be
  misread as mutually exclusive terminal failure stages.
- Replacing only the current payload with its nominal dimensions still gives
  release overlap for 15/44 requests. Existing placed models remain conservative;
  this is not a physical ground-truth comparison and does not authorize shrinking
  safety envelopes.
- Release Atlas labels are 42 reachable and 2 marginal; all 44 entry labels are
  reachable. These hints do not certify the current loaded scene or local path.
- The prior native experiment replayed all 44 at the original budget and at
  10 seconds: both sets returned the same refusal class. It separately expanded
  IK time and seed count on two seed0 representatives without finding a legal
  original-scene branch. Removing only the intersecting placed object in offline
  copies gave two place branches for both seed0 representatives. These are
  existing diagnostic observations, not new scoring or executable plans.

The geometric necessary-condition proof is limited to the specified exact
binding, pose, scene, payload representation, and ACM. It does not establish
that every allowed pose tolerance, grasp, continuous placement, or future
candidate is impossible. Search completion of each bounded local algorithm
does not establish mathematical IK infeasibility.

## Comparison rules for the new terminal case

| Field | Valid comparison | Required limit |
|---|---|---|
| Completed boxes and terminal reason | Compare observed run outcomes and the named stop mechanism | One run per version is not a success-rate estimate or capacity bound |
| Slot/native/branch quotas and consumption | Compare values under the same accounting contract | Slot counts are admitted pose quotas, not all generated poses or local calls |
| Candidate, admission, local, connection, certification counts | Compare stage distributions and where work stops | Different scene/map/grasp pools are different workloads; zero connections here means not reached |
| Local request outcome and fixed-target geometry | Strict paired comparison only after matching target pose, actual envelope and attachment transform, full scene transforms/shapes, ACM, model, limits, and seeds/budgets | Candidate IDs and seed0 labels alone do not establish equal inputs |
| Preparation and native time | Compare the same named boundary and scope | Do not compare service elapsed with caller/driver time, or sum nested intervals |
| Earlier filter rejection vs old native rejection | Match exact bound candidate semantics and retained obstacle/ACM input | An earlier negative on a different target is not proof it replaced an old native call |
| Search pool coverage | Compare declared accounting, scope, and counts | Different generated pools prevent interpreting percentages as the same coverage |
| Geometry proof | Reuse for a byte/semantically identical fixed target and collision model | Never propagate one grasp's negative to all grasps or treat retained boxes as physical truth |

`summary.json` includes the old detection dimensions, geometry/model hashes,
map epoch/revision, start joints, candidate limit and local snapshot identities
for the parent comparison. `local_candidates.json` provides all 44 per-candidate
joins, envelope dimensions, geometry digest, collision phases and witness
references. New-run inputs are deliberately outside this extraction's scope.

## Reproduce and validate

From any working directory, using the already installed message definitions:

```bash
/tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/g7_comparison/extract_g7_seed0_terminal.py
```

Expected output: `result=PASS`, `terminal=SLOTS_CAP`, `candidates=44`, native
counts `atlas_ik=116, local=44`. The script has no node/service initialization.
It verifies the terminal request/response manifest SHA, trace/CDR equivalence,
44 local CDR pairs against both the boundary journal and prior index, and exact
candidate joins. It writes `summary.json`, `local_candidates.json`,
`source_bindings.json`, and `sourceSHA.json` only in this directory.

`sourceSHA.json` hashes all inputs used by the extractor and the extractor
itself; `source_bindings.json` separately preserves compressed and raw CDR SHA.
No full metrics stream, other seed run, or future-box sequence is consumed.
The pre-existing combined feasibility JSON is filtered to seed0 immediately.
