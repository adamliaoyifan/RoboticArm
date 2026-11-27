# O3 archived layout replay and independent review

The source-bound replay passes all nine G7 decisions (original3, seed0 and seed2,
three boxes each). It recomputes 84 certified candidate scores and reproduces all
18 historical incumbent events, including every one of their 13 score fields.
The read-only review found no confirmed blocking defect in the changed selector,
ranking, preparation, planner or their focused tests. Exact reviewed file hashes
are in `read_only_review.json`; this is a review of those bytes.

The new selector changes two decisions on their original, independent maps:

| Case / box | Certified candidates | Incumbent parity events | Area band (cells) | Selection changed |
|---|---:|---:|---:|---|
| original3 / 1 | 14 | 1 | 90 | no |
| original3 / 2 | 6 | 2 | 91 | no |
| original3 / 3 | 12 | 4 | 91 | yes |
| seed0 / 1 | 17 | 1 | 86 | no |
| seed0 / 2 | 10 | 4 | 91 | no |
| seed0 / 3 | 7 | 2 | 109 | yes |
| seed2 / 1 | 12 | 1 | 86 | no |
| seed2 / 2 | 4 | 1 | 109 | no |
| seed2 / 3 | 2 | 2 | 111 | no |

For original3 box 3, neighbor gap decreases from 0.0939976223 m to
0.0775968932 m. Remaining rectangle stays 1,840 cells; opening-connected area
changes from 5,461 to 5,435 cells, within its 91-cell band. The historical
certified trajectory duration changes from 89.132339566 s to 98.049161339 s.
The chosen region moves from 2 to 1 within the original deepest-region window.

For seed0 box 3, neighbor gap decreases from 0.1248225858 m to 0.1173059274 m.
Remaining rectangle changes from 1,591 to 1,485 cells (0.6364 to 0.5940 m² at
20 mm resolution); opening-connected area changes from 4,781 to 4,749 cells.
Both changes fit its 109-cell band. Wall gap increases from 0.144822586 m to
0.345849660 m and historical duration from 55.879639476 s to 69.968435697 s.
These are explicit preference tradeoffs, not evidence of improved physical
capacity, throughput or global layout optimality. Fragment counts are unchanged
in both changed decisions. Both winners retain zero hull-boundary voxels and the
preferred floor/support layer.

## Input and scoring proof

`replay.json` contains complete scores, settled poses, old/new winners, new
eligibility/exclusion decisions, 237 input SHA256 bindings and 181 installed-module
bindings. Old selector/ranker source bytes are read from each retained G7
`runtime_sources.tar.gz` and checked against its build07 receipt. The current
selector and ranker are loaded explicitly by absolute source path, hashed, and
checked unchanged when replay finishes. Installed helpers match the G7 source
receipt; generated ROS wire modules have separately recorded hashes.

The admission `surface_identity` is a SHA string. ReadSurface is selected by the
admission map revision and geometry hash. Every decision has two matching
captures; their complete columns are equal despite differing request identities.
The bridge's grid arrays, confidence, centered origin, resolution, hull descriptor,
inner dimensions and grid dimensions equal the retained admission snapshot.
Snapshot raw SHA and confirmed-record-plus-confirmation identity are checked.
Each candidate's admitted measured dimensions and snapshot identity are checked.

Preparation and native trace streams are concatenated, so no global timestamp
sort is used. Each `timed_legs` row is bound to its exact CID using the preceding
parameterization timing interval and following whole-chain certification timing,
then to the exact `PLAN_READY` branch. Failed certifications are excluded. All 84
boundary-count rows have one corresponding successful certificate. This corpus
has unique candidate IDs per decision; repeats fail explicitly instead of silently
overwriting a dictionary entry. Unsupported cached recertification or missing
inputs produce `not_evaluated` output, never an inferred score.

Both original and current rankers recompute every score from the exact snapshot.
Their 84 scores agree field by field; integers/identifiers are exact, geometry
floats allow only 1e-12 absolute roundoff. All 18 archived incumbent score vectors
and their sequence match the archived selector. G7 did not record losing score
vectors: the other 66 scores are reconstructed, not claimed as directly compared
to nonexistent historical vectors. Each new decision also remains stable under
16 deterministic arrival permutations (144 checks in total).

## Reproduction and tests

From the primary workspace, with the retained G7 production install present:

```bash
bash docs/status/evidence/capacity_geometry_efficiency/20261127/layout/run_replay.sh /tmp/o3-layout-replay-new.json
```

The output must be a new path. `replay.json` and `replay.log` are the successful
final run. The script requires nine complete decisions, 84 certified candidates,
18 matching incumbent events and source integrity; missing input or parity
failure is recorded before nonzero exit. No live ROS node, Gazebo or machine scene
probe is launched. No historical G7 file is modified.

The independent focused run passed 6 tests. Exact environment and command:

```bash
source /tmp/elfin-compact-capacity-20261126/install-production/setup.bash
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH="$PWD/src/luggage_planning:$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PYTHONPATH"
python3 -m pytest -q src/luggage_planning/test/test_certified_layout_resolution.py src/luggage_planning/test/test_preparation_geometry_prefilter.py
```

Evidence: `review_focused02.log` / `.xml`. Root's separate 51-test selector and
prefilter run, 59-test integration run, and 41-test runtime run are referenced by
`read_only_review.json`; those root-owned artifacts are not part of this subagent
commit. Review covers floor/support/depth precedence, connected-opening priority,
area-band anchoring, retained prior losers, candidate certificate identity,
explicit boundary-count score shape, and moving proven rejection before atlas
augmentation and slot/native charging. The rejection fixture demonstrates nine
rejections followed by six actual native opportunities.

Failed attempts remain visible: root `replay_attempt01.log` used the SHA identity
as a dict; `replay_draft01.py` preserves that initial draft. This agent's attempt02
used the wrong workspace parent index; attempt03 exposed the legacy bridge's
implicit centered origin, now explicitly checked against the confirmed origin.
Attempt04 completed 9/84/18 parity before final source-module and permutation
checks were added. `review_focused.log` / `.xml` records a collection failure due
to a missing perception fixture import path; no product test ran in that attempt.
The corrected focused environment passed all six tests.

## Limits

These nine maps remain the actual G7 prefixes. New winners are never stitched
into later historical maps. Earlier geometry rejection may change which future
candidates reach native certification; this replay only compares the historical
certified sets. Physical capacity, future candidate coverage, new trajectory
outcomes, throughput and reliability remain `not_evaluated`. No frozen G7 data
was retired or rewritten.
