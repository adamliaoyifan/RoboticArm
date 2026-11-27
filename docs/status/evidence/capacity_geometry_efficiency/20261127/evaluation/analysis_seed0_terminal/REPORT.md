# Seed0 fourth-box terminal diagnosis

The frozen new run completed three boxes, then stopped during box 4 Prepare
with `SEARCH_INCOMPLETE`. **The missing witness is the outside-aperture IK state
needed to build a carry route.** All 13 attempted local candidates have valid
pick and place branches, but none of the 25 tried carry branches obtains a
valid outside/plane/inside tuple. No carry edge or whole-operation certificate
is attempted. Afterwards, upper-layer candidates consume most remaining wall
time in Python scene construction before their exact release targets are
rejected against the third placed-box model. This is a bounded search failure,
not a proof of ULD fullness, global unreachability or capacity improvement.

Frozen product: `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`.
Request: `observed-1795784643653940252`.
Terminal response: `driver/0642_prepare_response.cdr`, SHA-256
`48aaacb4f732987bf0094ad4f791c452c6fee855aa82f7b75430dbbdc756b2cd`.
The driver stage lasts **1198.912 s**, its request/response interval **1196.437 s**.
The preserved failure-stationary capture passed; capture is complete.

## Candidate and budget accounting

| Boundary | Observed terminal workload |
|---|---:|
| Retained poses / attempted / unattempted | 1357 / 342 / 1015 |
| Retained positions / attempted / unattempted | 625 / 282 / 343 |
| Bound admission branches | 1103 |
| Admission refused | 720: 418 release-hull, 244 release-occupied, 6 release-unknown, 52 support |
| Admitted branches | 383 |
| Materialized scenes | 380 |
| Geometric prefilter rejected | 365 |
| Time-deferred after materialization | 2 |
| Native candidates | 13 |
| Admitted but not materialized at stop | 3 |
| Local responses | 13 complete, all `LOCAL_PATHS_VALID`, each 2 pick + 2 place branches |
| Carry branch attempts | 25, all on `pick:generic-0` |
| Whole-operation certificates / certified selection records | 0 / 0 |

The scheduled candidate IDs join one-to-one to native local requests; all 380
materializations join their prefilter interval and subsequent branch decision
by trace order, slot identity, accepted admission and accounting status. The
365 rejected candidates are not charged native credits. Two prefilter hooks
return before recording a query when their slice has expired, explaining
380 timing intervals versus 378 captured candidate-prefilter diagnostics.
Neither a progress yield nor a rejected target represents a native attempt.

Final limits are slots/native/branches **32/64/32**, consumed **7/13/25**,
remaining **25/51/7**. The final scheduler reason is **SEARCH_DEADLINE**,
`floor_search_incomplete=true`; no outstanding RPC remains at response.
These unused global credits do not imply that floor work still had an active
phase allocation.

## Why floor work did not resume

The existing scheduler reserves one fifth of each quota when upper work exists.
Its floor branch limit is `32-ceil(32/5)=25`. The thirteenth floor candidate
records `PHASE_BRANCH_CAP`; all 25 branches have used the first native pick
branch, with at most two carry attempts per candidate. The second native pick
branch is therefore untried. The two identical cap trace rows are observations
of that limit, not two additional consumed branches.

At **195.890 s after the request**, the floor phase ends on its branch quota and
upper begins. This happens well before the original floor time boundary at
956.619 s. All native calls finish by that handoff. The next **1000.547 s** up
to response contain upper work: 365 geometric rejections and two time-deferred
materializations, with no upper native call and no stream-exhausted event.
Every rejected upper target has settled center Z≈0.958283 m in the container,
versus Z≈0.678283 m for every native floor candidate; the measured box height
is 0.296566 m, giving support heights 0.28 m and 0 m respectively.

The source mechanism is explicit in `search_schedule.py`:
`limit()` applies the floor quota, `_phase()` stops when that credit is used,
and `candidates()` gives upper work the overall planning deadline. It resumes
`floor_continuation` only if the floor remains incomplete **and `not stopped()`
after upper returns**. Upper has not exhausted its retained work when time
runs out, so the time guard prevents continuation. There is no permanent phase
flag forbidding a return. The seven reserved upper branch credits remain unused.

Reducing scene-copy time therefore does **not** itself guarantee more floor
attempts or a valid carry witness. It may permit upper work to finish earlier;
whether that occurs, which floor work resumes, and whether that work succeeds
are unmeasured counterfactuals. `phase_analysis.json` retains the exact phase,
quota and region-opportunity traces.

## The first missing carry boundary

| Native operation | Calls | Result |
|---|---:|---|
| Local endpoint paths | 13 | all valid, both pick/place branches present |
| Atlas IK hint checks | 52 | all exact-target checks succeed |
| Atlas pair connections | 26 | 22 succeed, 4 deadline; remaining hint evidence still permits all 13 local results |
| Align connections | 13 | all succeed |
| Aperture plane IK | 1800 | 150 succeed, 1650 fail |
| Aperture outside IK | 150 | all fail |
| Aperture inside IK | 150 | all succeed |
| Aperture connecting edges | 0 | not reached |
| Time parameterization / certification | 0 / 0 | not reached |

Each carry branch visits four headings, six points per heading and three seeds:
72 plane IK calls. Six succeed and each triggers outside/inside calls, giving
84 IK calls per carry branch and 2100 in total. `aperture.py` constructs the
connecting edges only after all three IK results are complete and successful.
The 150 recorded crossing rows explicitly say outside `NO_VALID_IK`, inside
`EXACT_TARGET_CHECKED`; no `aperture_edge` or `aperture_selected` event follows.
This directly locates why no complete route is available. The 39 connection
RPCs belong to Atlas pair checks and alignment, **not** carry edges.

Carry attempts last **5.514–5.603 s**, despite allocated branch windows of
190.658–466.796 s. Each outside IK request has a 0.2 s budget, returns complete,
and checks 60–180 states. The frozen native solver itself calls bounded
`setFromIK` with at most 0.05 s and then validates FK, bounds and collisions.
It has not enumerated all possible IK states. The 150 outside calls cover
26 exact scene/target identities across 13 attached scenes; repeated calls and
seeds are not 150 independent geometric targets.

Outside failures retain these **last collision contacts**: payload–link1 59,
payload–link2 81, container–link3 10. Plane failures also often retain
payload–pedestal contacts. These demonstrate that rejected checked states
collided, but the diagnostic stores only the last contact, not all IK rejection
causes or joint states. It is not cleared by a later collision-free state and
can appear even on a successful response. It cannot prove every possible IK
solution fails, identify the sole cause of every callback rejection, or justify
relaxing ACM/collision geometry. Exact target poses, seeds, scene hashes and
request/response identities are retained in `aperture_inputs.json` and
`native_events.json` for a subsequent bounded investigation.

## Time accounting and scene ownership

All values below are host-monotonic interval unions inside the captured
request/response window; service elapsed is separately retained in JSON.

| Caller stage | Calls | Host union (s) |
|---|---:|---:|
| Python `candidate_scenes` | 380 | 906.929 |
| Python `candidate_prefilter` | 380 | 121.817 |
| `carry_connection` including its IK children | 25 | 138.747 |
| `atlas_augmentation` including its native children | 13 | 7.652 |
| `local_paths` caller | 13 | 7.041 |
| Bound placement admission | 1103 | 1.805 |
| Align connection caller | 13 | 1.411 |

Scene construction, prefilter and carry intervals have **zero pairwise
intersection** and a combined union of **1167.492 s**. The enclosing
`root:whole_preparation` interval, 1193.088 s, is a parent and is not added.
All non-whole recorded stage intervals together cover 1194.172 s. All native
request/response boundaries cover only 106.608 s and lie inside caller stages;
that number is also not added. The first native local request starts at 8.212 s,
so this was not a 907-second startup stall.

| Materialized outcome | Count | Scene union (s) | Prefilter union (s) |
|---|---:|---:|---:|
| Later geometric rejection | 365 | 872.773 | 118.283 |
| Native candidate | 13 | 29.336 | 3.534 |
| Time deferred | 2 | 4.819 | 0.000017 |

`preparation.py` calls `materialize_candidate` before `endpoints.prefilter`.
`candidate_geometry.py` calls `build_operation_scenes`; `scenes.py` decodes one
private base and deep-copies the full scene separately for pick/carry/retreat,
then changes owned payload placement/attachment and phase name and serializes
three snapshots. Scene construction is Python-owned; the native IK scene cache
cannot remove it. All 2100 aperture IK responses report cache hits, demonstrating
that these native hits coexist with the Python construction cost.

Each actual prefilter request has 1734 world objects: 1728 OCC objects, three
placed boxes and three other objects. Its complete scene, world, robot-state
and ACM field hashes are identical across all 378 captured queries; target
geometry differs in every query. The three phase scenes still carry real
candidate-dependent payload geometry/attachment and settled target state.
An optimization must preserve those differences and all unrelated fields.
Reserialized CDR bytes are nondeterministic even for equal message fields, so
byte differences alone are not evidence of a changed scene. Both kinds of hash
are retained rather than treating mutable labels as cache authority.

## Fixed-target prefilter proof and comparison limits

After **15 synthetic controls passed**, all **365 rejected requests** were
replayed through the frozen pure prefilter with their own exact scene,
transforms, payload geometry and ACM. All 365 trace verdicts and all 378
candidate diagnostic records match. The 13 captured native-positive requests
produce zero false rejection. No native planner was called by this replay.

Every negative witness is at `place_release` against the **same third-box
static object**, `joint-operation-placed:fe9bc8daf03df7ef286d331581897d032d090e13b5dc0334fb78d017e6b89522`.
None is an OCC or entry-target witness. Tolerance-inset SAT overlap ranges
13.568–13.808 mm; this is a conservative model-overlap proof, not physical mesh
penetration. Its unsupported object remains deferred. These fixed targets
cannot supply valid local release evidence under their current collision policy;
this does not authorize shrinking that static model or relaxing safety margins.
See [the full proof](prefilter_proof/REPORT.md).

The [G7 comparison](g7_comparison/SUMMARY.md) uses only existing records and its
previous geometry study. Old G7 stops at **SLOTS_CAP** after 175.748 driver
seconds: 44 local calls all lack place branches, no carry is reached, and all
44 exact release targets overlap a retained placed model. The new run reaches
13 valid local candidates and 25 carry attempts, then stops on the deadline.
The earlier prefix report also proves different executed three-box layouts.
Measured box-4 width differs (G7 0.653769 m, new 0.691558 m), and scenes,
observations, poses, bindings, seeds and model identity differ. This is a
stage-distribution comparison, not a controlled estimate of any one change.

O2 demonstrably filters 365 fixed impossible release targets without charging
native credits. Its current placement after expensive materialization allows
more upper candidates to consume CPU time. O3's certified final selector is
not reached in this terminal request (no certificate), while proposal ordering
and the preceding executed layouts can affect the available workload. Their
individual causal contributions are not identified by these two different
runs. No capacity improvement or maximum is claimed.

## Smallest follow-up directions, not implemented here

1. Remove redundant full-scene copying while retaining private ownership,
   candidate-specific phase payloads and immutable output snapshots. Validate
   complete decoded fields and input non-mutation on archived scenes plus
   object/ACM/mesh/attached controls. This targets the measured Python cost;
   it does not establish more floor opportunity or carry success. Root's
   separate isolated development remains outside this frozen evaluation.
2. Review a bounded upper visitation interval that can yield to retained floor
   work under the same total branch/native/slot limits. A focused control must
   show that a stream of upper prefilter rejections cannot consume all remaining
   time while floor work is retained, without declaring either stream exhausted.
   The current trace proves this opportunity gap, not which alternate policy
   succeeds. No scheduler or budget was changed here.
3. For the carry miss, use the retained 26 outside scene/target identities and
   seeds to investigate a finite alternative waypoint/seed set in a later
   authorized offline planner experiment. Keep the actual payload, ACM, model
   and collision policy. Capture per-IK rejection counts and rejected joint
   states, which are missing now; a successful alternative still needs the
   complete outside/plane/inside edge chain and whole-operation certification.
   Extra outer-loop wall time alone does not change this fixed sampler.

## Reproduction, qualification and scope

`capture.json` binds the terminal driver/request/response snapshots. The bounded
7370-row journal contains only this request window, and every consumed native
request/response is checked against its stored/raw hashes and joined IDs.
`analyze_terminal.py` verifies response/trace equivalence, all materialization
joins, native identities, carry parent/child intervals and phase attempt counts.
It uses the frozen campaign evidence helper and the already-controlled interval
helper. `verification.json` records an identical second analysis and focused
invariant checks. Source and artifact hashes are retained in the companion JSON
files and `SHA256SUMS`.

Run the final aggregation with a fresh absolute output path:

```bash
PYTHONDONTWRITEBYTECODE=1 /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 \
  /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/analyze_terminal.py \
  --output /tmp/seed0-terminal-repeat.json
```

`inspect_terminal.py`, `analyze_native.py`, `extract_aperture_inputs.py` and
`analyze_phases.py` preserve the preceding extraction steps and exact file
pointers. Their fixed output names are intended for an empty copy of the analysis
directory; retain existing outputs when repeating. Native inputs remain at their
manifest-bound original paths. The prefilter proof preserves its initial
byte-valued-field export error and corrected run; no failed native result was
rerun or overwritten.

No full metrics stream, new ROS/native call, sim launch, scoring operation or
frozen product/tool modification occurred. A subtask's initial broad read of the
saved launch header inadvertently displayed future-sequence metadata; it was
not used in selection, computation or online feedback and is disclosed in its
report. All replay and diagnostic input selection uses this terminal window
or the already completed G7 case. Later runs' sequence data was not used.
