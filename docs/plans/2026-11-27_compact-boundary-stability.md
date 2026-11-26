# Compact capacity continuation: fixed-boundary stability and local-call evidence

This is a measured continuation of f013c670's capacity objective, reviewed and
implemented by Codex under the user's eng/reviews/test authorization. Preserve
g4/g5/g6 failures; no same-freeze scored retry. G6 product23bb4bef passed prepare
with274323276 nonterminal CDR bytes, then refused before release on one newly
sensor-occupied cell(73,78,1). A separate unrecorded local-call completion makes
LiDAR audit incomplete. Original3 and mixed sequences remain not_evaluated.

## Evidence and limits

Exact early/late maps with identical actual attachment reproduce pass/refusal;
substituting predicted attachment does not remove refusal. Six representative
raw-to-masked points and frozen-container first-ray controls agree within0.43mm.
No per-point fusion mutation ancestry or all-world occlusion proof is claimed.
27 archived accepted bindings were rejudged on the exact late map: the selected
binding fails, alternatives exist that passed native whole-chain certification
on the original map and geometric admission on the late map. This does not
certify their motion on the new map or predict their alternative observations.
Evidence: compact_capacity_exploration/20261126/diagnosis/placement_g6/.

## Implementation

1. Add a pure request-local geometric ranking feature: count represented grid
   cubes crossing fixed configured hull faces that intersect the bound release
   envelope under the existing obstacle margin. Derive origin/resolution/shape
   from the pinned map and planes from the configured hull. Exclude the -X
   opening as a fixed face. No simulator reference, new distance constant,
   occupied clearing, unknown conversion or modified admission predicate.
2. Among already certified candidates within the existing floor/support and
   anchored adjacent-depth window, prefer fewer such boundary intersections,
   then apply existing remaining-space/contact/trajectory tie breakers. This is
   a conservative observation-stability preference, not a collision or future
   capacity certificate. Record counts per certified candidate and timing.
3. Local native calls record an identity-bound caller terminal even when a
   deadline/cancellation/transport exception prevents a response. Audit caller
   completion separately from server completion. Never manufacture server
   results or forgive a request lacking both response and valid caller terminal.
   Historical G6 lacks this record and remains incomplete.

## Decision-complete offline controls

Zero unexpected failures/errors/skips. Geometry controls: nonzero floor datum,
axis-aligned and rotated payload, sloped face, grid-origin phase, doorway with
no fixed-wall penalty, interior zero versus boundary positive, unchanged input
arrays, empty boundary set. Selection controls: boundary preference precedes
space within the eligible window; support/floor and no-cascading depth anchor
remain; only certified alternatives participate. Replay all27 exact accepted
G6 bindings, retaining original predicate parity and matching prototype boundary
counts. Verify selected alternative and counterfactual late-map verdict, labelled
geometric only. Measure construction/query time and retained array bytes.

Local-call controls use controlled futures/clocks: success, pre-dispatch stop,
deadline without response, cancellation, transport exception and late completion;
no duplicate submission while outstanding. Real CLI audit controls require
healthy response and healthy explicit caller-abandonment cases to exit0 with
separate server metrics; missing terminal, wrong identity/hash/timing and forged
response_received=true must remain nonzero. Preserve original G6 judge output.

## Integration and scoring

Fresh clean isolated build/install; affected installed suite plus existing native
whole-chain/safety controls. Reuse previous geometric replay only if actual
consumer identities match; otherwise repeat affected replay. Freeze exact source,
profile, helper identities and argv with same-owner review explicitly disclosed.
Fresh non-scored rehearsal before scoring. All other workload/budget/resource
limits and stop semantics in f013c670 remain: coverage1 once -> original3 once ->
three mixed seeds once,64 boxes/seed,1200s prepare/execute,32/64/32 search quotas,
12h/seed,128GiB/seed,384GiB campaign,20GiB reserves, no future sequence to planner.
Stop downstream on any failed prerequisite. One pass per unit proves that finite
execution only; no reliability target or physical maximum is inferred. Keep per-
box timing, exact adopted/physical-reference poses, same-layer gaps, actual-hull
floor utilization and separate stop reason/resource/capture verdicts.
