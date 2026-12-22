# Placement

The optional `batched` search policy screens exact bound placements into finite
position batches before native motion. Position/orientation/support identity is
separate from grasp alternatives. Its position window and batch cursor do not own
another global budget: SearchSchedule retains layer/global credits, SearchSession
retains validity and resources, and CandidateWorkflow retains native phase,
connection and certification semantics. Geometry ranking cannot authorize motion;
only a complete certificate and current-input finalization can leave preparation.
First-certificate return applies to the legacy placement preference within this configuration. Existing interleaved
and legacy policies remain available; production defaults do not change.

Request-local joint search represents settled placement poses in container
absolute coordinates. Orientation IDs identify dimension permutations; physical
rotation and measured grasp identity remain distinct. Six permutations are
representable, but the current qualified operation allows only horizontal WDH
and DWH. An unsupported configured flip must refuse explicitly. Search records
reference the existing immutable map/scene; they do not own a second map.
Callable local, connection, timing and certification stages retain the original
geometry and execution boundaries. A partial local witness is never execution
authority. Legacy remains the default search policy during qualification.

The joint scheduler admits a work item only when its full frozen native solver
allowance fits the active request deadline. The solver enforces that allowance;
transport, serialization, evidence capture and result bookkeeping consume the
same request wall budget. The solver allowance must not become a shorter caller
deadline. Native certification receives its explicit allowance separately.
No returned witness is admitted after the session deadline or invalidation.

How a box is proposed inside the container after detection. Hull identity,
clipping, and the `ComputePlacement` failure taxonomy stay in
[container_geometry.md](container_geometry.md). What may fill the occupancy
map and the payload box is [real_scenario.md](real_scenario.md): live
perception plus allowed priors, not catalog/GT/planned pose.

The default ROS 2 Humble ComputePlacement entry and complete-operation
preparation both call `luggage_packing.placement_query.placement_query` over an
admitted surface and same-source 3D volume. It uses the existing
`placement_solver` geometry enumerator. A separate FreeSpaceModel + `placement_scoring` path exists
for offline replay and the unported ROS 1 planner. That path is not the live
node until the node and this document switch together.

Production ComputePlacement obtains O/G inputs through the shared
`luggage_mapping.snapshot.SnapshotPort` contract. Each request uses one admitted
native surface and full volume; G's summary, surface and dense pages retain one
original token. `placement_map_inputs` converts container-absolute surface heights
to the solver's floor-relative datum and preserves the explicit native XY origin.
Volume states, active mask, XYZ origin and resolution are unchanged. Admission
uses the captured source's epoch/generation, never the current subscriber's
generation substituted into older evidence. G `volume_grid_g_cells=false` is an
explicit refusal; its default is true. There is no production topic fallback.
The explicit legacy `volume_evidence_source=""` topic path remains compatibility
only and cannot authorize a complete operation. Shared Compute inputs do not
by themselves qualify G whole-operation prepare, execution or initialization.

G's surface contract exports the authoritative hull floor/ceiling directly, as
the native query grid does. Reconstructing these bounds from center +/- height/2
can change their binary values; consumers must not need a relaxed geometry
comparison to join exports from the same immutable map.

Hard rules:

- Candidate generation enumerates discrete support-surface poses. It is not
  Monte Carlo sampling from a pose prior.
- Each enumerated pose is a complete oriented payload box. Center-point
  placement checks are invalid (same rule as the hull document).
- Hull, overlap, and top-clearance gates run before ranking, retention,
  `top_n`, or first-feasible selection.
- Stacking on previously placed cargo is allowed only on **known** support.
  Unobserved columns may land on the a-priori floor (`peak ≈ floor_z`,
  `support_source=floor_prior`). Stacking on an unobserved surface
  (`peak > floor_z`) is `unknown_above_floor`.
- `surface_2d` occupancy must come from live depth and/or a verified
  measured commit ([real_scenario.md](real_scenario.md)). An unverified
  planned slot, catalog size, or `GetCurrentBox` is not occupancy. Current
  Humble planned-geometry commit is `RS-2` / `RS-3`, not the contract.
  Node-level depth integrate is closed (`RS-1`).
- `request.placed` is not an observation. Compute validates it against an
  available committed ledger; without one a nonempty request copy refuses.
  The admitted O/G volume remains authoritative, including when no object
  instance ledger exists. A planned slot must not populate that volume.
- The floor prior is legal when no map has been published, as empty-floor
  **existence**. It must not claim the interior is empty of cargo (`RS-4`).
  A rejected map must fail closed, not answer from the floor prior.
- `ComputePlacement` must fail closed until `height_source=MEASURED_SUPPORT`.
  TOP_ONLY is a detection, not a placement payload (`RS-8` closed).
- Place **motion** (cartesian, OMPL, or any later search) must plan against
  the same cargo occupancy the solver reads. A collision world of only URDF
  plus `scene_manager` boxes is not occupancy. Current Humble traverse is
  tracked defect `RS-27`.

## Candidate generation (live Humble)

Frozen floor/layer/depth region membership uses `FrontierRanking.region_key`,
the exact first three ranking fields. Classification does not compute footprint
topology or side-gap scores; full ranking still computes those for ordering.

### Bound attachment admission (call-route consolidation)

The packing production owner is `PrepareJointOperationV2` followed by
`ExecuteJointOperationV2`. Independent V2 placement and motion tools consume
the same admission core and do not authorize another packing execution route.

For a concrete grasp, `AttachmentGeometry` is the sole uncertainty owner.
Packing consumes a read-only geometry view containing measured dimensions,
the complete box-to-envelope transform, conservative dimensions and digest;
it never applies growth again. Nominal centers are always container-absolute.
At the settled pose, measured dimensions determine support and physical
nonpenetration. At the release pose (the configured release gap above the
settled pose), the complete conservative oriented box must fit the hull and
known-free volume. This phase distinction was confirmed by the user on
2026-11-16; downward uncertainty is not a physical support footprint.

Production preparation binds measured contact geometry before constructing the
three private phase scenes. The same selected-pose admission consumes that geometry;
a refused branch builds no phase scene. Accepted branches retain complete scene
isolation, foreign objects and collision permissions. Geometry binding, admission
and scene construction have distinct timing events. A request-owned immutable
`CandidateBindingContext` validates the pickup association once, before pure binds;
standalone binding still validates and every new request revalidates. No mutable
scene or unchecked ownership token is shared. Admission replay stores the
actual transform, observed hull/map identity, effective predicate parameters and
settled/release poses; missing archived fields remain unavailable, not defaults.

Within one pinned request, proposals are ordered by floor/support height, then a
common depth region of width equal to the maximum current measured horizontal
projection across the two horizontal orientations. Within a region preserve the
largest connected known-free remainder, minimize fragment count, favor boundary
and observed-neighbor contact, then use occupied bounding-box expansion and stable
ties. These values rank proposals, never certify robot reachability. Actual
contact-bound hull erosion adds boundary/neighbor proposals without deleting the
original finite pool or excluding alternate grasps. Centre is an ordinary candidate.
The exact-geometry/layer frontier owns a resumable producer cursor. Producer work
and admission are bounded per yield;128 checks form a ranking window, never an
exhaustion claim. Cached accepted pairs, pending window and pair dedup belong to
that same cursor, so multiple placement consumers cannot split or lose a window.
Raw proposal order inside a regional cursor is support height/descending X/stable
identity. A request-level schedule gives each live region a bounded opportunity
to produce one admitted native candidate, deep to shallow, before revisiting a
region. Refusals and progress ticks do not finish a turn: a faster producer must
not consume the shared quota while another region is still producing. Each visit
receives a share of remaining phase time; expiry defers the cursor and exhaustion
removes it. Neither outcome asserts robot infeasibility. Boundary/interior/contact
associations do not make an atomic execution group. Retained nominal targets are
eligible immediately, without waiting for the frontier suffix. Pending/paused
work and exhausted work have distinct diagnostics; a quota never proves bin-full.
After the ranked first choice, existing measured poses are visited by progressive
XY subdivision, interleaved with the bound frontier. This avoids draining one
boundary strip before interior depths/lateral positions. No coordinate is added
or rounded. Ordering is cached per region; rebinding a measured pickup contact
to these targets still requires exact bound admission and full native validation.

After reserving final validation time, floor receives80% and upper20% of search
and discrete credits when upper work exists (upper credits rounded up). Unused
shares transfer without resetting consumed counts. Native caps are checked before
pulling/materializing another candidate. Pose identity, not proposal name, charges
placement credits at dispatch, never speculative generation. Request-local
region/pose/branch progress is observable. Region-opportunity receipts identify
admitted turns, exhausted streams and time deferrals separately from nominal
proposal attempts. Regional turns count admitted opportunities, not producer
ticks; their count is diagnostic, not an additional improvement stop limit.
After first certification, improvement gets half the remaining search time,
subject to the existing phase, request and discrete-credit limits. Retain the
bounded certified contender set and each contender's exact scene identity; a
failed improvement cannot erase the incumbent. Cancellation or latest-map/
observation refusal still forbids issuance. The fixed certified-depth window,
grid-resolution area bands and complete comparison order are specified under
"Compact placement proposals and selection" below. They are soft geometry
preferences, never reachability or future-capacity certificates. Atlas
missing/zero seeds do not reject candidates; exact native checks remain decisive.
Contact geometry uses request-local exact-input caches; no yaw quantization,
quality-evidence reuse without identity, or future cargo knowledge is introduced.

Nominal search results are proposals until the actual grasp geometry has
passed this admission. An envelope bound to a provisional centered grasp
cannot exclude an eccentric grasp. Proposal truncation cannot be presented
as exhaustive geometry search. Full carried-arm motion, aperture transit and
retreat still require the shared trajectory certification. The same geometry
and snapshot binding applies during map refresh and before release.

`generate_candidates` slides an axis-aligned footprint over the
container-local 2.5D height map:

Native grid coordinates use the producer's declared XY origin, retained as
`origin_local` by the typed-surface adapter. Grid shape is a cell count, not a
new origin: ceil(extent/resolution) can extend the final cell beyond a hull face.
Selected-target support, generated centres and scalar/vector boundary scans
must consume that same origin without recentering or resampling. Historical v1
dictionaries without an origin retain their documented consumer fallbacks;
these derived values must not be presented as native producer provenance.

- Production accepts directed quarter turns `{0, π/2, π, 3π/2}`. Footprint
  calculations reuse two rectangle classes, but all requested physical
  headings survive candidate generation, retention and slot serialization.
  Floor and observed-top placements use the same native-grid surface/volume
  admission for each heading; the cross-product is covered by
  `test_placement_floor_stack_headings.py`.
  Bounded retention reserves one preferred, one existing feasible candidate
  nearest the container's XY centre, and one shallow alternative per heading
  before filling the remaining packing order. The interior proposal is a
  fallback when the actual eccentric payload cannot use a wall-adjacent target;
  its coordinates still come from the admitted finite query, never a fixed goal.
  Complete-operation `candidate_limit` counts up to eight placement proposals,
  each with at most two directed contact proposals under one shared deadline.
  A smaller caller budget
  can limit actual trajectory attempts; exhaustion is not proof of no space.
- `peak` is the maximum `height` under the footprint.
- The box rests on that surface: `z = peak + box_height / 2` in
  floor-relative coordinates.
- Default map resolution is 0.01 m with `stride_cells=1`; see
  [cargo-grid ownership and startup configuration](cargo_grid.md). OCC XYZ,
  surface XY and the startup floor prior share one configuration source.

`floor_prior` is a synthetic all-unknown, height-zero grid used when the
planner has no accepted `surface_2d`. The floor's **existence** is geometric
(scene_tf), not a perception claim. It is not a sampling distribution.
The production query requires known-free evidence for every intersecting voxel
of the candidate's complete nominal box, including floor-supported candidates.
Unknown/inactive/missing/short data refuse. Integral volumes accelerate these
queries without reducing source resolution or eroding occupied voxels. The
3D origin Z is container-absolute; the legacy 2D `floor_z=0` is floor-relative
and must never be substituted for that origin. Side face contact has zero
intersection volume; positive penetration is rejected.

## Stacking

A previously placed box becomes a support surface when its footprint columns
are `occupied` (commit rasterized as `SOURCE_GEOMETRY`, or sensor-occupied
once depth integration exists). Face contact with a placed AABB is allowed;
positive-volume overlap is a capacity reject.

By default `placement_query` and `SelectedPoseAdmission` share one
`HorizontalContactSupport` calculation. The optional
[continuous policy](#continuous-physical-support) changes raised contact estimation. The native policy requires all of the following.

- every positively overlapped column above the floor has a known surface or
  independent clearance evidence as specified below;
- only native upper faces at the requested box bottom contribute contact area.
  Equality uses a numerical 1e-9 m epsilon, not a sensor error tolerance;
- exact clipped contact area / continuous footprint area is at least
  `min_support_ratio` (default 0.6). Lower ledges and holes do not contact the
  horizontal bottom; they remain in the collision map;
- the box centre's vertical projection lies in the convex hull of actual contact
  patches. The centre pixel need not itself contact anything. More than half of
  a rectangular footprint's area guarantees this condition; lower configured
  thresholds use the explicit clipped-patch convex hull;
- remaining top clearance is at least `clearance_margin` (default 0.03 m), and
  hull, overlap and same-snapshot known-free XYZ volume gates pass.

For a pinned observer snapshot, a free column labelled verified geometry can
cover a non-contact part of the footprint. Require a versioned retained or
settled cargo projection explained by its collision box, and only sensor-free
or model cells throughout the active column. Require uninterrupted active
cells from the floor through the first sensor-free cell above the model.
The target bottom must be at or above that cell's lower face. Initial or
declared free, pending cargo and unknown columns confer no such evidence.
Recheck the exact retained boxes, the full target volume and the conservative
release envelope. This evidence supplies no contact or XY proposals
and requires at least 60% measured contact elsewhere. With continuous support,
each footprint starts at its highest intersecting native face. Intersecting
clearance columns and retained bounds can raise that bottom within the measured
layer's settlement limit. Recompute it after any horizontal correction.
The native policy retains its original face heights. The model is a
collision constraint. Its pose does not establish physical flatness or an
observation of the box underside.

A native height map cannot establish physical flatness or subvoxel slope. A
resolvable ramp with insufficient same-height area refuses; accepting quantized
contact is not a hardware stability qualification. Production does not use the
span of heights within a 5 cm band as a physical tilt proxy. `support_tol` still
serves historical same-layer classification; it is not production contact area.
Direct offline solver/structural calls without the shared support dependency
retain their legacy band/span behavior solely for archived compatibility. They
are not a production admission route. No extra launch switch selects this rule.

There is no API to target a specific prior box. Stacking is an automatic
candidate at XY cells whose `peak` is that box's top.

The new shared production query defaults nominal `same_layer_clearance_m` to
zero, per the user's 2026-11-12 decision permitting final side contact and
forbidding penetration or pushing into place. A configured positive process gap
still applies. This layout rule does not change measurement uncertainty, motion
collision margins or release height. Legacy direct solver calls retain their
historical 0.05m fallback only for explicitly selected offline compatibility.
The straight insertion corridor is a ranking hint; it cannot rule out curved
full-arm routes. Full-model, grasp-bound trajectory validation decides motion
feasibility. Support and unknown-space rules remain hard gates.

The user's 2026-11-12 aperture ruling makes entry topology a hard requirement:
any robot geometry or carried payload entering the ULD must pass through its
configured opening, never through another boundary. This does not require a
straight opening-to-placement trajectory. Derive opening pose, extent and inward
normal from the scene geometry; fixed world coordinates and a single fixed
entrance joint pose are not substitutes. An entrance constraint on one link
point alone cannot establish whole-robot or payload passage. Retain complete
static geometry and validate full-model, attachment-bound paths. This paragraph
states the required behavior; current joint-operation implementation has not
yet demonstrated this gate end to end.

The `joint_operation` preparation root owns opening-waypoint generation; external
callers do not supply entrance points. `joint_operation.aperture_geometry` derives proposal regions
from scene corners and the already-conservative grasp-bound payload.
`joint_operation.aperture_tool_geometry` derives the fixed tool component from the same full URDF;
its projected bounds rank/propose passage geometry, while native collision checks
remain authoritative. `joint_operation.aperture` refines qualified atlas/current
joint seeds to ordered exterior/plane/interior poses and connects them before the
existing local place-entry pose. It tries alternative points and directed headings
within explicit parameter bounds (`aperture_max_points_per_heading`, default6;
`aperture_max_ik_seeds`, default3). Exhaustion means incomplete search.

The crossing connections carry standard MoveIt position path constraints in
`PlanSnapshotJointPathV2`; endpoint checks, OMPL and sampled output enforce them.
Their shared exact joint knots remain inside the public carry leg, preserving
the existing six-leg/barrier contract. `trace_json` records selected world poses,
joint solutions, provenance and stage times. Full-chain certification independently
requires an opening-plane FK witness when the payload starts outside. A payload
already inside the complete normalized hull does not require exit/re-entry.
The production root requires an explicit `scene_tf_config` and verifies configured
static container mesh/pose and pedestal geometry before search and on later scene
reads. This implementation does not redesign the separate local down/up release
and retreat policy, nor establish an observed full-model simulation baseline.

### Hull gate and rectangle order (G3 HULL-GATES, 2026-10-25)

Final-placement hull legality is full closed-hull containment of the
conservative envelope — all eight corners, the -X aperture face included —
with `hull_margin` charged to walls, ceiling and the chamfer only. A
floor-resting box touches the floor by design, so the floor keeps zero
margin (`contains_oriented_box(floor_margin=0)`); charging it there rejects
every floor slot. Route transit through the aperture keeps
`contains_oriented_box_through_aperture` at the corridor/waypoint call
sites; it never judges a final placement.

A surface map that carries a `geometry_descriptor` which does not normalize
is a named error (`HULL_DESCRIPTOR_INVALID`); only descriptor-less legacy
cuboid fixtures run without a hull kernel (then hull legality stays with
the injected validator).

The footprint rectangle used by the same-layer and overlap gates is emitted
in convex corner order. The historical crossed order fed SAT a
self-intersecting contour whose edge normals lose the footprint's width
axis, reporting overlap for diagonally separated rectangles (false-positive
only; counterexamples under evidence
`occ_owner_b1/placement_hull_gates_g3_20261024`).

## Scoring (flatten first)

Live score, defaults in `placement_solver._default_params`:

```text
score = 0.5 * support_ratio
      + 0.3 * clearance_score      # remaining height above the box, in [0, 1]
      + 0.2 * compactness          # 1 - peak / inner_h
      + 0.15 * confidence_ratio    # fraction of sensor cells only
```

Weights do not change after a commit. The height map changes, so stack
candidates appear. `compactness` and remaining clearance both reward **low**
placements: fill the floor before climbing. `w_compactness`'s comment
("prefer low placements (good stacking)") means leave headroom for later
stacks, not stack now.

`confidence_ratio` counts only `confidence=sensor` cells. Geometry-committed
tops and `floor_prior` columns score 0 on that term.

`solve_placement` selects the feasible minimum by its deterministic key: lower
support layer, deeper center, route clearance, straight-corridor hint, score
and stable ID. The Humble node keeps
`top_n=2000` so corridor and aperture gates see deep slots, not only the
highest scores.

Stacking wins once no feasible floor slot remains (floor tiled, remaining
floor lost to overlap / hull / corridor, or clearance under a full-floor
occupied map).

## Bound carried-payload target prefilter

Whole-operation and standalone carried-place endpoint transport check the
actual local request before native IK: current conservative payload dimensions,
box-to-tool transform, release/entry targets, full private scene and its ACM.
The checker composes each world CollisionObject pose with its BOX primitive
pose. A strict overlap is a rejection only for that exact binding; it never
vetoes another grasp or placement. A proof-only inner box accounts for the
native checker's accepted TCP position/orientation residuals, so exact-target
touching or small overlaps within that tolerance cannot become false vetoes.
Submitted dimensions, geometry and safety margins are unchanged.
The frozen scene index stores world AABB half extents once per obstacle; each
release/entry target computes its proof-box extents once per call. These reuse
the same broad-phase arithmetic; strict boundaries, SAT axes and witness order
remain unchanged. Extents are rebuilt with the scene index, never across maps.

The prefilter interprets world-frame boxes only. Unknown frames, unsupported
shapes, malformed geometry and ambiguous permissions defer to native checking;
absence of a witness is not a collision-free certificate. Atlas labels and
finite IK/connection failures do not enter this geometry verdict. No verdict
cache is maintained. Rejected requests retain their exact CDR and geometry
witness with `native_submitted=false`, separate from actual native RPCs.

The three operation phase snapshots express payload ownership, not three
independent worlds or tasks. `scenes.build_operation_scenes` decodes one private
baseline, preserves unrelated obstacles, switches the owned payload between
world and attached state, and serializes each phase before the next mutation.
Only immutable snapshots escape; neither another candidate nor the scene owner
shares this mutable message. Unchanged meshes need no per-phase deep copy.
Native local checking already uses one `PlanningScene`, switching payload state
while searching pickup and placement branches. The operation planner connects
those branches into six legs and requires whole-chain certification, with explicit
attachment/release barriers. Sharing static geometry must preserve these phase
states, exact scene/ACM identity and the independent query robot state; it does
not justify an unchanged payload collision state or reuse of a finite IK failure.

## Reachability atlas on the live node

`placement_planner_node` may annotate solver candidates from the reachability
atlas. In the shared query a box-center TCP query affects ranking and
diagnostics only: an unreachable center grasp cannot rule out all legal offset
grasps. Reachable/marginal scores remain available. Complete-operation planning
queries the actual bound grasp's TCP, consumes contact/transit seeds, and must
validate the carried payload and full robot trajectory. Atlas identity failures
remain explicit; a ranking prior is not a motion certificate.

The active scene file selects the atlas cell. A scene hash that matches
`data/reachability_atlas` loads `config/atlas_runtime.yaml` (simulation,
`scene_tf.yaml.example`). A scene hash that matches
`data/reachability_atlas_deploy` loads `config/atlas_runtime_deploy.yaml`
(`scene_tf_deploy.yaml`). An explicit `atlas_runtime_config` overrides
that match. No match keeps the simulation cell.

The simulation runtime is the certification
cell: `hash_policy: strict`. Atlas identity is the reachability identity:
the MD5 of the place-reachability subset of the scene file
(`compute_reachability_scene_hash`: container, robot base and attachment
fields, numerically rounded) plus the MD5 of the live `robot_description`
on `robot_state_publisher` (the same MD5 the atlas builder stores). The
whole-file scene MD5 (`compute_scene_tf_hash`) is a diagnostic only;
comments or pickup-platform edits must not change admission. Strict mode loads the atlas only when both
hashes are present and match the atlas metadata. Otherwise
`ComputePlacement` returns `ATLAS_IDENTITY_UNVERIFIED` and does not
hard-reject or re-rank. `hash_policy: warn` on the deploy cell may keep a
mismatched atlas; that cell is not a certification result.

`TrajectorySelector` grid paths use the same two hashes. Under `strict`,
a missing or mismatched hash disables the grid
(`GRID_DISABLED_SCENE_TF` / `GRID_DISABLED_URDF`) instead of searching
stale connectivity. The motion planner refuses IK seeds from an atlas
that fails the same check.

### Atlas is a prior for route search

Whole-operation slot ranking can use a centred-contact attachment envelope,
the configured release gap, exact container hull and same-source O. This is a
cheap ranking proposal, not a change to the nominal box size or a placement veto.
It retains blocked/outside-envelope proposals as fallback; actual offset contact,
payload geometry and native whole-arm trajectories remain authoritative. The
purpose is to avoid spending the bounded native budget exclusively on nominal
wall-touching boxes whose existing conservative envelopes cross the ULD wall.
The clearance hint projects the enclosure's full transformed orientation into
container axes, including measured contact tilt. Its dimensions are tool-aligned
and must never be combined with the nominal box yaw. The projected AABB is a
conservative ordering hint; it does not replace native oriented collision checks.
The same hint also includes existing world-box geometry from the frozen private
PlanningScene, transformed into container axes. This includes retained placed-box
enclosures which may extend beyond the O observations. That overlay gets no new
padding, does not alter O or remove scene objects, and remains a ranking hint.

The shared production query does not use `atlas_unreachable` as a slot veto.
The legacy `placement.hard_reject` option affects direct/offline annotation;
the shared query records that rejection as a center-grasp hint and preserves
the independently established geometry verdict. `hash_policy: strict` checks
that the loaded artifact matches
this robot and scene. A matching atlas still does not reject unknown or
low-confidence unreachable cells before a route is built. Inside
place-route search the atlas ranks and seeds; it does not decide
feasibility. An atlas miss, a failed atlas seed, or a sampled-cell IK
failure is not proof that the continuous configuration space has no
route; online IK, collision checking and certification decide.

The wavefront sampler can additionally store `branch_joint_margin`,
`branch_joint_travel` and `branch_kind_by_seed` for each paired seed. Margin is
the signed distance to the offline IK URDF's actual limits; travel is the L2
distance between stored transit/contact joints without winding shortcuts.
These optional arrays survive load/save. They do not certify an edge or carry
payload geometry. `atlas_prefer_branch_quality` on whole-operation preparation
can order refinements by larger margin, then shorter local travel, retaining
storage identity and all online checks. It defaults to false until paired
deployment replay establishes benefit; artifacts without hints keep storage
order. Existing sample-domain lift/height policies are not physical reachability
bounds. An autonomous recorded case is stratified by nominal settled bottom
height and measured box height, explicitly distinct from observed stacking.

Certification of one whole route is one `ValidateRouteV2` request.
`CERT_BUDGET_S` is 2 seconds of service time, measured from callback
entry through the last leg. Edge construction is outside that clock.
The selector's wall clock includes scene composition and must not
reject a route whose `service_time_ns` is inside the budget. A service
that does not answer is still bounded by the 5 second client timeout.

Route search (`grid_path_search` / `route_producer`) is state-conditioned:

- Every hop is solved from the **actual frontier joint state** (the real
  endpoint of the previous edge), not from a per-target seed chosen in
  isolation.
- Short constrained hops (`INSERT`, `DESCEND`) are first solved as
  continuous local IK from the frontier (exact refine seeded by the
  frontier q). Same-branch destinations are tried before any destination
  on another elbow, wrist or heading branch; those are deferred, not
  deleted.
- Each goal's branch is back-seeded up the entry hops to the last
  joint-space hop (`PORTAL_TRANSIT`), so a goal on another branch has a
  same-branch cartesian chain and the branch change is made in that
  joint-space transit.
- When a continuation fails, the search backtracks to the nearest upstream
  choice that can change the result (hover goal, then entry, then slot)
  instead of only retrying another final IK. Multi-branch goals stay as
  ordered alternatives of that full-route search.
- A 180-degree heading alternative is legal only when the frozen
  attachment transform and payload geometry are re-checked for that
  heading; an equal rectangular footprint is not sufficient.
- The request budget (10 s total, 2 s per edge) is shared across
  expansions. A failure class (goal, edge class, reason) that fails
  `MAX_SAME_FAILURE_PER_GOAL` (3) times stops building for that goal, so
  the next goal and slot get attempts.

The frozen Reason code (`NO_FEASIBLE_ROUTE`, `PLANNING_BUDGET_EXHAUSTED`)
is unchanged. Each refusal also carries `detail.search_outcome`:

| search_outcome | Meaning |
|---|---|
| `UNREACHABLE` | Every goal was tried, no failure class was capped, no budget refusal. |
| `SEARCH_INCOMPLETE` | Budget, a budget refusal or a failure-class cap left alternatives open, or no IK seed refined onto any goal. Not a reachability verdict. |

`UNREACHABLE` means only that the bounded alternative set was exhausted;
it is not a proof that no configuration-space route exists.

`BIN_FULL` is packing capacity only and is never either case.
`detail.coverage` reports edges built, goals tried and left open, capped
failure classes and budget refusals.

## Occupancy update after place

Required source of `surface_2d` is live depth integration and/or a verified
measured commit. Gazebo physics and MoveIt collision objects are not the
cargo map. See [real_scenario.md](real_scenario.md).

Current Humble path (tracked defect `RS-2`, `RS-3`, `RS-6`; `RS-1` closed
at the node/service):

`/cargo_map/integrate_cargo_view` → stamp-matched cloud →
`CargoVolumeMapper.integrate_points` (`confidence=sensor`). Fail-closed on
unsettled, hash/revision mismatch, stale/duplicate stamp, missing TF, or
empty view. The service still reads
`/luggage/semantic/cargo_points_untracked`, not the tracker-gated pickup
track.

Post-place eval views do not wait for a YOLO mask. The driver unprojects
the depth image, keeps points inside the planned resting box (slot center,
suitcase size, yaw, 0.05 m margin), and publishes that crop on the
untracked topic. The slot is a crop, not a painted occupancy: an empty crop
does not call the service and does not change `map_revision`.

View order after retreat is `aim` at the portal, then `lookback` (portal
eye raised 0.20 m and backed off 0.15 m along the opening normal). The
in-container lift is not a cargo view. Each view's
`expected_map_revision` is the previous view's `resulting_map_revision`
when that view was integrated, otherwise the stats revision. The sequence
stops at the first view with `footprint_hits >= 1`, integrate success, and
a revision increase. A view with no footprint hit keeps `empty_reason` in
`TARGET_NOT_IN_FRAME`, `TF_TIME_MISMATCH`, `DEPTH_INVALID`,
`BOX_CROP_EMPTY`, or `MAP_FILTERED`. An empty view is not a success.
YOLO bbox, confidence, and mask counts are diagnostic only. The observe
pose is not frozen (`cargo_view_policy.frozen` is false).

`/cargo_map/add_placed_box` → `CargoVolumeMapper.mark_placed_box`:

1. Record the box on the commit ledger (idempotent within 0.05 m center/size
   and matching yaw).
2. Rasterize the interior as `SOURCE_GEOMETRY` voxels (lock against
   free-space misses).
3. Bump `map_revision` and republish `/luggage/cargo_map/surface_2d` plus the
   commit ledger.

Eval pack drivers currently pass the **planned** slot into AddPlacedBox, not
a measured settled pose (`RS-2`). Humble has no `VerifyPlacedBox` node
(`RS-6`); eval labels `VERIFIED` from `ign model --pose`. Nothing in the
product loop calls `IntegrateCargoView` yet (`RS-7`); the OCC-1 eval driver
is the node-level caller.

`surface_map_2d` remains the solver join contract: per-column top occupied
height above the inner floor, plus `state`, `clearance`, `confidence`,
`geometry_hash`, and `map_revision`. Next `ComputePlacement` reads that
peak. The defect is what is allowed to raise the peak, not that the solver
reads a height field.

`/scene_manager/add_placed_box` only inserts a MoveIt collision object. It is
not a cargo-map commit.

A skipped map commit leaves the height field empty. The next plan can then
propose a floor slot through the real box. Duplicate commits do not bump
`map_revision`. Voxel tops are `(top_occ + 1) * resolution`, so a committed
top can sit slightly above the geometric lid.

## Place motion through occupancy

O production uses PrepareJointOperationV2/ExecuteJointOperationV2 with the shared
full-model private scenes. Independent SelectPlacePathV2 is a read-only adapter
over that core, not another packing orchestrator. It receives actual
AttachmentGeometry and a pinned OperationMapSource. Nominal support and release
enclosure use SelectedPoseAdmission; native endpoints, opening routing and
timed certification use the same frozen conservative transform. Compute's O
obstacle margins come from the explicit collision policy shared with planning.
No consumer grows the attachment again.

The candidate-path/selector mechanism below describes explicit legacy/frozen-G
compatibility. It is not selected by the O production or diagnostic profiles.

`ComputePlacement` choosing a feasible slot is not permission to carry.
Every place-motion planner (cartesian interpolation, OMPL, or a later
search) must query the **current** cargo occupancy at the request
`geometry_hash` / `map_revision`. Occupied cells and unknown-above-floor
cells are obstacles for the swept payload and arm. Empty-floor existence
(`floor_prior`) is legal only when no accepted map exists.

A single straight cartesian to the slot, collision-checked only against
MoveIt URDF and `AddPlacedBox` scene objects, is a defect (`RS-27`).
Gazebo contacts are not a substitute for that occupancy query.

### Candidate paths

When a place segment is planned, the planner must produce a **set** of
paths (N ≥ 2 whenever the first candidate is in collision, below the
cartesian fraction gate, or has no IK), not one discarded line plus one
failed OMPL call. Methods may include raised/offset cartesian waypoints,
alternative yaws already feasible at the slot, and free-space search.
Each candidate that collides with occupancy is infeasible, not a scored
backup.

### Path selector

A selector picks among remaining collision-free paths by a scalar cost
with three occupancy terms (weights live in planner config, not in
call-site constants). When `ComputePlacement` returns more than one
feasible slot, the selector scores every feasible `(placement, path)`
pair. Placement quality is a fourth cost term so a cheap path into a
worse slot does not beat a slightly longer path into a better slot.

| Term | Meaning |
|---|---|
| Placement | Solver score of the target slot, inverted so better slots cost less. |
| Dimension | Swept payload size versus remaining occupancy clearance and opening aperture. Penalize paths that need more width/height than free columns allow. |
| Safety | Minimum clearance from the swept payload and arm to occupied and unknown cells. Collision is infeasible; near-miss is a cost. |
| Efficiency | Path length, estimated duration, and cartesian fraction. Prefer a short high-fraction carry when it is still safe. |

Execute the minimum-cost feasible `(placement, path)`. If the set is empty, fail closed
with a motion/path reason (`PLACE_PLAN_*` or a dedicated path-infeasible
code). Do not relabel that as `BIN_FULL` or `PLACE_CANDIDATE_EXHAUSTED`.
Retain every tried path and rejection reason in the dump (same rule as
exhausted placement candidates).

`TrajectorySelector` keeps the scored set: geometric variants and, when a
reachability atlas is loaded, shortest paths on its reachable cells. The
atlas is a path prior here. It does not generate placement slots.
`motion_occ` applies the winner before `PlanMotion`. A `joint_path` segment
executes those joint knots with an occupancy sweep and does not fall back
to `RRTConnect`. `motion_planner_node` still injects occupancy and re-sweeps;
it does not select. `RS-27` stays open until a scored run shows every
transit and traverse took the selector path.

## Replay / redesign path (not the live node)

`FreeSpaceModel` replaces the sliding window with a persistent heightmap,
committed-box AABBs, LBCP support polygons, and exact stack-center poses.
`placement_scoring.score_candidates` adds `proxy_score` (EMS regularity,
corridor, reachability atlas prior, …) plus `w_floor_first=0.60`.
EMS tiles stay axis-aligned empty cuboids for indexing; regularity and the
blocked-deep term clip those tiles to the seven-face hull.

`proxy_score` without that term is structurally stack-biased: a committed box
top scores high on support and observation confidence, an unobserved floor
scores 0. The floor-first term restores flatten-first for replay. On this replay path the reachability atlas is a **score prior**, not the
candidate generator. The live selector may also use it as a path prior.

Offline replay (`packing_replay.FreeSpaceModelStrategy`) and
`scripts/ros1_reference/placement_planner_node.py` use this path. Humble
`placement_planner_node.py` does not.

### Execution target admission and search ranking

An already selected placement is re-admitted at its actual continuous pose
against the current typed surface and same-snapshot XYZ volume. The production
query and execution admission share `SelectedPoseAdmission`: directed quarter
turns, continuous footprint support, hull, known-volume and non-penetration.
The finite search lattice, ranking and retained pool size generate proposals;
they do not authorize or refuse a previously selected pose. A dimension update
never snaps that pose onto a new lattice. Full-model trajectory validation owns
arm and conservative attached-payload motion clearance.

A new whole-operation preparation admits the original stationary pickup
observation within the existing physical-observation age window. Execution
admission and consumed-plan replay retention share that original-acquisition
window plus the configured preparation watchdog. After admission, a single
bounded action may retain the immutable observation under the confirmed
stationary-before-seal/fixed-after-seal premise. No stage refreshes acquisition
time; perception-owner binding, current map content and full native suffix
checks still apply. Root and executor use the same preparation watchdog.

Whole-operation ranking uses the frozen measured top normal for its centered
attachment proposal and includes the existing local pre-place descent sweep.
It must not replace a measured tilted normal with an ideal vertical relation or
score release clearance as though it guaranteed descent clearance. This remains
a cheap ordering hint: exact offset/full-footprint contact qualification and
full-model native local/whole-path checks are the authorities; blocked ranking
proposals are retained as fallback.

## Production policy priority and candidate continuation (2026-11-15)

Floor/lower support first, then deeper placement within the same native-grid
support layer, is the packing order. Payload-AABB clearance is a ranking hint
within an equal layer/depth, not a reason to move an entire shallow group first.
Directed-heading/interior/shallow diversity chooses retained membership; retained
rows are restored to packing order before execution. Historical direct ranking
callers may still explicitly use the old clearance-first order.
Interior membership compares support height before distance from the XY origin;
a central box top must not displace an available interior floor alternative.
For that interior reservation only, the existing same-snapshot payload/hull
clearance hint precedes XY centrality within a support layer. This retains a
useful clear alternative beside preferred deep boundary candidates; hints never
reject a target or replace the actual directed attachment and native checks.

Within equal layer/depth, production prefers smaller added XY bounding area of
already observed occupied columns above the floor. This layout-expansion hint
uses native cells and the complete candidate footprint; unknown cells and
planned slots do not create cargo. It does not predict future box arrivals or
prove optimal packing. Clearance and remaining score distinguish later ties.

Preparation consumes one immutable admitted pool through a bounded cursor.
`placement_batch_size` (default4, range1..32) partitions traversal for continuation
and traceability; it does not enlarge the request's candidate_limit, global native
candidate/branch limits or deadline. Each batch records offsets and pinned-map
scope; each placement attempt records rank and why later fallback was reached.
For the bound-admission production route, each ranked boundary/interior target
pair offers its already verified contact alternatives before another target pair
uses native work. The outer placement scheduler keeps that work group together;
phase handoff can suspend inside it without losing a pending branch. Every
contact/target bind still receives independent exact admission. The other
contact's geometry-specific frontier and all original placements remain pending;
finite caps need not reach them. Eccentric contact refinement follows the initial
verified-contact round. Standalone fixtures without bound admission retain the
original two-contact placement interleaver. These are search opportunities, not
a guarantee that both contacts or every target fit within native/global budgets;
a shallow success is not proof that deeper work was exhausted.
Truncation or exhausted search budgets remain SEARCH_INCOMPLETE, not physical
unreachability or a full bin. This bounded search does not prove every deeper
point has been considered.

The autonomous three-box production diagnostic supplies no floor/stack task
override. Explicit task intents remain available to focused capability tests.
Three automatic placements are a smoke check, not stacking or capacity proof.

Capacity diagnostics use `scripts/production/freeze_capacity_workload.py` to
freeze the installed catalog's weighted mixed sequence (64 boxes, seeds 0/1/2)
and spawn-only profile/catalog bytes. `simulation.py --profile-config ...
--box-count 64 --start` consumes that profile and runs the same autonomous
cycle, keeping one map epoch and per-box capture. Nominal catalog dimensions
never feed perception, placement or map construction. The sequence seed does
not control OMPL. `BOX_LIMIT_REACHED` means only the experiment cap was reached;
candidate exhaustion and unclassified failures do not prove geometric capacity.
Failures retain the original boundary reason and completed count.


## Compact placement proposals and selection (2026-11-26)

The complete-operation route combines observed-boundary frontier, support-layer
maximal empty rectangles and retained interior coverage on every measured box.
The first retained target remains an opportunity before compact target pairs;
additional proposals never remove retained poses or enlarge search credits.
Rectangles and side-gap metrics are pure per-snapshot hints, not another map or
support authority. Their 2D projection may miss a high obstacle: all targets
still receive actual bound-envelope/volume/support admission and full native
motion certification. Unknown is neither free nor a measured cargo boundary.

Within the preferred floor/support layer, the deepest certified region anchors
a fixed window containing that region and its next shallower neighbor. Selecting
a shallower winner never advances the anchor; uncertified hints cannot anchor it.
Eligible certified solutions first minimize overlap of their bound release
envelope with represented grid cubes crossing fixed configured hull faces,
using the existing volume obstacle margin. The -X doorway is excluded. This
request-local geometry count is an observation-stability ranking hint, never a
new obstacle, admission override or probability estimate. No occupancy is changed.
Then retain rectangles within a one-cell perimeter band of the best remaining
rectangle, followed by the same band around the best opening-connected area.
The band is `ceil(2*(measured_width+measured_depth)/resolution+4)` cells, shared
by all candidates of this request. It is a grid-scale ranking preference, not
a calibrated uncertainty bound or an extra geometric clearance. A disconnected
opening is never grouped with a connected opening. Among the retained plans,
compare fragmentation, continuous occupied-face gap, projected side overlap,
wall gap and layout expansion, in that order.
Only then compare depth region, certified trajectory duration and stable identity.
Retain every certified contender within the existing branch budget: a later
rectangle can change the preference band, so dropping earlier losers would make
selection depend on arrival order. Trace every complete score, certificate
index, eligibility band and first deciding field, including unselected plans.
Connectivity seeds use the actual aperture lateral projection, not the entire
-X wall; connectivity is a 2D ranking hint, never payload/arm reachability proof. Distances
to grid faces are labelled as such; unequal neighbor heights do not disqualify
adjacency above the support plane. This is a bounded online heuristic with no
future sequence access and no assertion of optimal capacity.

Qualified atlas lookup may rank a bounded pair of geometrically admitted tool
targets before expensive scene materialization; no-seed/mismatched hints never
reject a placement. Native refinement and full-arm trajectory checks keep their
existing authority. Incumbent improvement uses the original remaining-time
fraction and credits; regional round count is diagnostic rather than a second
stop limit. Every new map requires a new snapshot-local layout context.


Post-release views retain the existing maximum of three motions and empty-tool
native safety checks. Measured top verification remains the adoption requirement;
once it passes, predicted lower side-face samples with no occupied map evidence
may still rank the remaining views. Facing/field-of-view predictions only select
measurements, never fill the map. Side coverage is best effort, not a new safety
threshold or a reason to clear a measured obstacle. Every next preparation and
execution uses the updated map and unchanged complete admission.

Post-release `released_geometry_evidence.json` separately records temporal
qualification of newly sensor-free cells. A complete interval of existing O
receipts is required; a global map timestamp cannot date an individual cell.
This qualification does not authorize replacing the retained static payload
bound. That requires an independently qualified spatial error bound for the
negative observations, including sensor, calibration and cell coverage errors.
Until it exists, the retained object and the attachment uncertainty policy stay
unchanged even when the temporal interval qualifies. Top coverage remains a
release observation criterion, not a complete measured object model.

## Post-release top completion (2026-12-01)

Default `operation_post_place_completion_policy=top_fresh` stops additional views as soon as existing top validation passes on a snapshot integrated after release and at/after settling. Side visibility is diagnostic, never an exit gate. An already accepted but stale snapshot gets at most three stationary captures; it cannot authorize success or justify a side-only move. Early acceptance requires neither camera calibration nor side reconstruction. Every exit emits one `explore_side_completion.json` receipt, including zero-view success and faults; uncomputed side counts are null, never zero. The existing return-ready chain is unchanged. The retired `legacy_sides` selector is rejected before starting observation. Thresholds, unknown semantics and maximum three-view cap are unchanged.

## Experimental trajectory postprocessing boundary (2026-12-01)

`trajectory_postprocess` and the standalone `trajectory_postprocess_worker` are
offline computation components, not execution authorities or enabled runtime
optimizers. Inputs must carry the exact frozen model, full scene, attachment,
ACM, path constraints and required anchors. Worker state sampling and derivative
extrema checks do not replace complete certification of the controller curve.
Any future runtime consumer must bind the budget owner's `current` callback to
the complete incumbent input identity, preserve event barriers, and independently
certify a candidate before adoption. Current-identity failure invalidates both
fallback and candidate. Generation, certification and failed attempts share the
original deadline; observation attempts additionally share one per-box budget.
See `docs/status/PLACEMENT_EFFICIENCY_20261201.md` for implemented and unverified
parts. This component does not change production planning or execution defaults.


## Experimental canonical geometry candidate mode (2026-12-02)

`operation_search_mode=canonical` uses the existing bounded batch workflow with
actual-support-layer credits. It is opt-in until the canonical geometry KR1-6
gates pass. The legacy/shared/joint/batched composition remains available.
Generator phase cannot grant a pending floor proposal access to upper reserves:
slots, native opportunities, branch attempts and floor time use actual support.
Only exhausted producers and no pending upper positions return an unused reserve.
Compact XY moves re-query the pinned footprint, choose its measured highest
contact/floor height and rerun hull/support/volume admission; inherited Z is not
a support observation. Quota, incompletion and exhausted work are not infeasibility.

The canonical mode binds admission and native scene composition to the same
versioned object records from O. Nominal dimensions remain the support/layout
view, while exact phase envelopes remain the collision view. Model occupancy
cannot create support. A changed compact footprint uses the current native
surface again before admission. Existing sensor-free cells inside a retained
object no longer authorize a placement. The current original attachment error
model is preserved pending independent settled spatial qualification.

The approved explicit `builtin_1cm` observation policy may also condition a
settled replacement on a declared engineering assumption, with identical
simulation/hardware semantics. It affects observed-free-space erosion only;
it does not replace carried uncertainty. Whole-cell erosion records both the
requested bound and effective grid distance. Its receipts distinguish policy
admission from calibrated spatial qualification; absent evidence never adds a
view or grants free volume. Production default promotion remains gated by the
frozen unified-envelope installation and closed-loop acceptance.

Each canonical pending-release publication records one frame-qualified
`cargo_envelope_accounting.json`, bound to the actual sealed attachment and
the published authority digest. Directional extrema use the same expanded
corners and continuous tool-pivot yaw family as the collision envelope.
Ordered increments distinguish width/depth growth, height growth, yaw,
position error, and box representation/roundoff. These are an ordered
decomposition, not independent error estimates or authorization to shrink.
Carried, release-pending and retained phases preserve the same collision
shape; only qualified settled replacement can remove occupied volume.
No accounting calculation belongs in per-candidate or cache-key work.

After a canonical release has registered cargo, candidate unknown-blocker
reports remain diagnostics and cannot request container-view recovery. The
mode requires `top_fresh`; the release explorer still emits its normal zero-view
receipt when the fresh top gate already passed. Geometry qualification failure
cannot reopen observation. Pickup observations of a new arriving box remain
separate from container recovery.

Canonical post-release admission checks two identities separately: the requested
layout slot must equal the issued plan's nominal settled target; the supplied
FK-derived released-box target must equal the release transaction's saved
`released_target`. Native revalidation supplies both and uses that same derived
target in collision scenes. Do not compare the nominal slot against the derived
target, snap away actual release geometry, or enlarge endpoint tolerances to
make those distinct quantities equal. Missing derived identity refuses.

## Switchable complete-operation placement preference

`operation_placement_policy:=legacy|priority` is the composition switch, mapping
unchanged to prepare's `placement_policy`. Default is legacy. This is separate
from `operation_pipeline_mode` (reuse/prefetch) and `operation_search_mode`.
Priority requires canonical or batched search; incompatible choices fail at the
configuration boundary rather than silently changing geometry or search mode.
The current production canonical profile needs only this one preference switch.

Priority uses one tuple for batch ordering and certified incumbent replacement:
floor, one-native-cell depth band, perpendicular boundary-anchor pair, worst
avoidable narrow-gap excess above max(0.05m, required geometric clearance),
current-box-unusable cell count, fragmentation,
layout expansion, support height. Motion duration and stable identity break
remaining certified ties. Depth follows the existing -X opening contract;
coordinates remain exact. The one-cell band is a preference tolerance, not a
coordinate snap or enlarged safety tolerance.

Faces are recorded separately with axis/sign, observed-grid or hull source,
nominal distance, required envelope/margin clearance, avoidable excess, target-met
and geometric-limit flags. Unavoidable safety clearance is not treated as a
layout defect that sorting could remove.
An anchor lies within one native cell of the envelope/margin-offset boundary;
this is a proposal preference, not proof of physical face contact. Open space
at least the current box's shortest horizontal dimension is not penalized as a
narrow gap. The residual score unions all fitting allowed horizontal nominal
footprints on known-free cells, then counts uncovered cells. It does not prove
3D accessibility, future-box waste or packing capacity.

Nominal EMS corners supplement the original offset proposals. Both use actual
support rebinding and the same envelope/volume/full-arm/retreat admission. Unsafe
nominal anchors are refused; no safety threshold is relaxed to meet the5cm goal.

Priority retains a complete incumbent and grants half the remaining request
wall time once for improvement. Worse certificates cannot replace it. Pending
coroutines resume across20/40s visits without a new position/native allocation;
full work that cannot fit is deferred or explicitly reported unavailable. Atlas
hints use those visit grants instead of the legacy1s total refinement window.
No stage allowance or global/layer quota is increased. A work item over40s is
reported VISIT_ALLOWANCE_LIMIT, not repeatedly dispatched or declared infeasible.
A full resumed visit with no dispatched work stops revisiting that pending item
(NO_PROGRESS_WITH_FULL_VISIT), retaining its unfinished diagnostic record.
Certification retains its existing reserve, and actual overrun remains visible.
Cancellation, invalidation and late results never authorize execution.

`priority_search_result` records the incumbent, unfinished/unattempted positions,
whether each outranks the incumbent, unavailable allowances and terminal reason.
`priority_time_ledger` separates elapsed time, available work, reserved final
certification and overrun; there is no simultaneous native call in this driver.
Stream exhaustion and resource limits are never labeled container-full. Batch
bounds mean the incumbent is best among certificates found, not a proof that all
possible placements were considered. Legacy remains default pending real A/B.

## Measured-size cargo planning (2026-12-03)

New attachment geometry defaults to zero uncertainty limits: use the measured
oriented cuboid, preserving its tool-relative translation and quaternion rather
than computing a tool-aligned enclosing box. Candidate generation, admission,
phase scenes and certification consume this same frozen geometry. Both placement
policies use this default; policy selection changes ordering, not cargo size.
Nonzero explicit limits retain the swept-envelope implementation. Collision
clearances, support, unknown blocking, scene identity and certification remain.
Zero limits are an explicit engineering model choice, not measured zero error.
Existing frozen records/registered obstacles are not rewritten or shrunk; restart
with a fresh cargo authority for an all-measured-size experiment. Historical
nonzero-envelope inputs remain conservative. Do not reuse old certificates for
new attachment identities. Sensor OCC remains observation-owned.

### Planar-only padding amendment (2026-12-03)

The latest user-selected default supersedes zero-size inflation above:
`planar_padding_m: 0.01` adds 1 cm to each local X/Y face of the measured box
(width/depth each +2 cm). Local height, measured centre and orientation stay
unchanged; yaw and position uncertainty remain zero. A tilted box retains its
measured orientation; its world AABB is not its local dimensions. The policy
resolves once to dimension-bound fractions in the existing geometry wire and
digest, so phase reconstruction and transport never reapply padding. Original
measured dimensions remain unchanged for support and target synthesis. Explicit
legacy four-field uncertainty configs remain supported; mixed configs refuse.
The release gap stays a separate check.

### Measured OCC, safety-envelope body (2026-12-08)

Occupied cells and coalesced voxel runs enter collision at their measured
size. The carried and released body is the safety envelope from
`planar_padding_m`. Production `collision_margin_m` and
`vertical_collision_margin_m` are 0. This supersedes the per-face OCC
expansion that earlier notes left in place. A nonzero margin would grow
the OCC obstacle a second time and is not the operating policy. The 5 cm
release gap is unchanged.

Simulation physics does not collide that cuboid. A spawned suitcase uses
`meshes/suitcase_shell.stl`: the visual mesh after a soft-strap component of
at most 80 triangles and under 0.04 m thickness is removed. The visual mesh
still contains those straps. Carry and release share the same shell file.

Bound-target broad phase packs frozen world centres and half-extents into float64
arrays. It preserves scalar centre-difference arithmetic and object/phase order;
only surviving pairs enter the unchanged SAT proof. Rebuild on scene/ACM change.

Frozen target half-extents have one packed owner; do not also retain per-obstacle extent arrays.

Connected-component ranking extracts horizontal runs in one grid-wide array
pass, then joins only overlapping runs in adjacent rows. Empty rows separate
components; diagonal cells never connect. This changes no topology scores or
snapshot-local cache keys and writes no input grid.

STEP3 ownership migration is experimental: `ownership_ledger` accounts physical
immutable byte allocations and explicit owner replacement only. It is not a
replacement for SearchSession's total resource accounting: container/index fees,
mutable writers and in-flight ownership must be migrated and reconciled before
its payload counter may participate in admission. Semantic witness validity is
independent of physical allocation sharing.

Experimental STEP3 event accounting tracks object ownership edges and public
container mutations, polling untracked nested mutable values conservatively.
Legacy accounting remains the default and the independent shadow oracle; shadow
compares unique payload bytes, not differing index representations. Resource
checks, validity, pins and eviction order remain owned by SearchSession. Final
root attribution is report-only and included in its measured accounting interval.
Connection paths use immutable bytes-backed binary64 rows. Search traces seal
only recursively immutable builtin rows into internal blocks; mutable rows keep
original aliases. Public plan/trace materialization preserves values and order.

### Continuous physical support

The default remains `native_horizontal_contact_v1`. The opt-in
`continuous_plane_contact_v2` separates the issued collision bottom from
the fitted physical plane and a bounded predicted vertical drop. Python
receives the bottom relative to the interior floor and compares it with
container-absolute patches after adding the floor once. A drop estimate
never moves the box, changes a voxel or shrinks a retained solid.

The observer lease supplies verified elevation statistics. Only valid
sensor-occupied columns on connected, uniquely attributed tops can earn
raised contact. Partition both measured heights before robust plane fitting
and predicted inlier heights afterwards by repeatedly taking the densest
interval within the coplanarity band, preferring the higher interval on ties.
For plane roughness, inlier checks and bearing, use the variance of each
column mean (`var_z_m2 / max(1, scan_count)`). Spatial residuals retain their
full weight. One layer must independently cover the required fraction
of the nominal footprint with clipped, disjoint patches. A strict majority
proves centre inclusion. All contributing directions must alternate.
Unknown space, higher native faces, model clearance and exact cargo and
release collision checks remain independent vetoes.

Before comparing depth, observed C++ selection prefers raised candidates
with support at least `min(1, min_support_ratio + 0.08)` when the minimum
is below one. Lower-margin legal poses remain eligible. Floor ordering and
the Execute admission threshold stay unchanged.
