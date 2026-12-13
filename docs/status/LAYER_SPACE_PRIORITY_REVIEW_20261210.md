# Whole-layer usability: recorded-candidate optimization review

This is a read-only audit of the approved preference: floor first,5cm depth
groups, then whole-layer residual usability using the current estimated box
and allowed horizontal orientations. Product code and installed modules were
not changed. No native solver, ROS world, or execution was started.

Sources: six completed A/B preparations on ONE frozen inputs03 scene, seeds0/1/2,
from `planning_demand_v2/20261210`; A26cd9d24, B0bb39929. Review checkout0bc98cb2.
These are not six independent layouts or multi-box evidence. Prior failed gates
and frozen matrices remain unchanged.

## Direct finding

Every run recorded56 distinct scored poses. Each contains the same alternative
with a better approved leading tuple (floor,5cm depth group,unusable cells).
Every score joins to an exact pose from candidate_accounting;0 missing joins.
Native response identities and valid WorkResults corroborate the alternative's
historical full certification. No new live execution authority follows.

| Quantity | Historically selected | Alternative |
|---|---:|---:|
| Container centre X m | 0.527741093 | 0.505000000 |
| Container centre Y m | 0.267198219 | -0.215000000 |
| Container centre Z m | 0.653567668 | 0.653567668 |
| Legacy depth index (2cm) | 10 | 12 |
| New5cm depth index | 4 | 4 |
| Legacy not_corner | false | true |
| Avoidable narrow-gap excess m | 0.050 | 0 |
| Current-box unusable cells | 820 | 638 |
| Current-box unusable area m² | 0.3280 | 0.2552 |
| Total remaining known free cells | 6384 | 6384 |
| Covered by some fitting current-box footprint | 5564 | 5746 |
| Fragments | 6 | 6 |
| Existing layout expansion m² | 0 | 0.596703 |
| Largest known-free2D rectangle m² | 1.700 | 1.666 |
| Nominal fitting footprint origins | 5272 | 4712 |

The alternative is22.741mm shallower, within the same fixed5cm bin anchored to
hull.half_x=0.745m. Y moves482.198mm; this is not a small pose correction in all
axes. Candidate coordinates and orientation remain exact. The raster is2cm,
so182 cells=0.0728m²,22.20% less unusable area. An independent exhaustive
rectangle-cover calculation reproduces820 and638 without calling the production
integral-image helper. Depth grouping boundary semantics are explicitly fixed
for this analysis; no pairwise fuzzy comparator is used.

The old ordering prefers finer depth first, then corner status and gap, before
whole-layer area. It therefore rejects this layout preference even after full
certification. Under the approved leading criteria the alternative is better;
no unapproved tie-break order was invented in this review.

## Timing evidence and its limits

Time to the first valid alternative certificate, measured from the first timing
interval (not an exact callback-start timestamp):

| Seed | A first alternative s | B first alternative s | B complete preparation s |
|---|---:|---:|---:|
| 0 | 42.082 | 21.714 | 311.099 |
| 1 | 48.143 | 22.537 | 311.910 |
| 2 | 47.530 | 25.730 | 346.075 |

These times prove the alternative already existed, not that preparation may
safely stop then. Unknown/unexpanded better candidates and useful same-layout
motion alternatives remain possible. Reordering changes native random-stream
consumption and deadlines, so this is not a simulated new-policy speed result.

After the first alternative certificate, B spends57.092/64.219/67.630s in
28/28/27 certification-stage intervals for candidates whose new leading score
is strictly worse. This includes refused attempts and nested RPC overhead.
It is historical workload attribution, not measured recoverable wall time;
shared upstream results and changed search paths must be accounted for in A/B.
No connection-stage totals are added to these overlapping costs.

The alternative does not universally shorten motion. Shortest already-certified
alternative nominal sequential leg durations versus the selected plan:

| Seed | B selected s | B alternative s |
|---|---:|---:|
| 0 | 70.785 | 124.930 |
| 1 | 97.909 | 47.386 |
| 2 | 59.071 | 124.327 |

These are timed trajectories, excluding sensing, barriers, return and actual
execution. The better area proxy accompanies a2% smaller largest rectangle,
fewer fitting origins, and greater footprint expansion. Thus neither area
improvement nor earlier certification proves improved physical packing capacity
or total box-cycle time. Keep these tradeoffs visible instead of hiding them
behind one scalar.

## Highest-value implementation opportunities

1. **One preference contract across the whole search.** Use the approved floor/
   5cm-depth/whole-layer-usability prefix consistently in grouping, proposal
   ranking, final certified selection and lower-bound pruning. Changing only
   `PriorityRanking.evaluate` leaves the original per-cell generation/pruning
   inconsistent. Widening a depth group alone can increase search work.
2. **Compute the grasp-independent spatial score before expanding grasps.** The
   nominal whole-layer mask and footprint score consume the frozen map, current
   measured dimensions, permitted horizontal orientations and exact placement.
   Binding-specific envelope/clearance checks remain later and unchanged. A
   strictly worse three-component prefix cannot be rescued by a faster motion
   or better suffix under this comparator; equal/better prefixes remain eligible.
3. **Use sound bounds for finite proposal groups.** Skip a whole group only when
   its exact minimum prefix and all dependent continuation bounds lose to the
   incumbent. Unseen generated continuations, incomplete input or missing bounds
   cannot be treated as infeasible or discarded. Preserve the existing search
   window and quotas while reducing useless work within them.
4. **Reuse whole-layer scoring inputs, not just exact pose IDs.** For seed1B,
   17,306 registered aliases contain12,037 exact poses but only5,868 distinct
   nominal raster inputs (eligible-height mask plus clipped footprint rectangle).
   These are potential scoring-equivalence groups, not actual cache-miss counts.
   Reuse only scalar raster metrics under a snapshot/dimension/orientation key;
   do not merge precise placement, geometry, support, contact or motion identity.
   The existing exact-pose cache already removes some repetition. Additional
   benefit must be measured before implementing local-update complexity.

The measured seed1B whole preparation still includes214.056s native/RPC-stage
union. Faster scoring alone cannot meet120s. The main opportunity is avoiding
expensive motion/certification for positions proven worse under the intended
objective, while retaining all necessary geometry and final validation.

## Verification before production changes

- Keep old policy/configuration and frozen evidence. Validate depth-bin boundaries,
  exact pose preservation, and shared ordering/prefix semantics with controls.
- For finite controllable sources, compare pruned versus unpruned outcomes;
  unknown/equal bounds must survive; cancellation and incumbent retention remain.
- Re-evaluate BOTH selected poses using the same new metric contract. Do not
  compare differently ordered score vectors as if their fields were unchanged.
- Replay unchanged valid native witnesses and certify every new output. Compare
  preparation wall/CPU/RSS, selected layout fields, nominal motion time and all
  failures; then actual cycle time when the existing observation/live gates pass.
- The previous certificate-count non-regression gate conflicts with intentionally
  avoiding dominated full solves. Any future revised gate must be explicit and
  prospective; the prior failed verdicts are not changed here. Final quality and
  fixed-witness validation must not be replaced by cache-hit or certificate counts.
- Current-box2D usability is a proxy: not simultaneous packing count,3D support,
  future-cargo guarantee or full-arm accessibility. No50x or120s claim is supported.

## Evidence

`docs/status/evidence/layer_space_review/20261210/` in this worktree:
`manifest.json`, `recorded_rescore.json`, `certified_times.json`,
`independent_area.json`, `work_opportunity.json`, `shape_tradeoff.json`,
`path_tradeoff.json`, and the corresponding replayable analysis scripts.
Two consecutive recorded-score reviews produced identical output SHA256s.
The independent footprint oracle, raw native-response checks and route-digest
joins pass. The initial diagnostic import error is retained in
`work_opportunity.log`; corrected execution is in `work_opportunity_v2.log`.
