# C++ joint decision shadow module

The opt-in [live simulation adapter](live_decision.md) submits a draft to the existing Prepare owner. The following scope describes offline qualification.

This document covers `luggage_decision_core`, an isolated shadow module under
`PLANNING_CPP_JOINT_DECISION_MVP_20261211.md`. It does not replace production
`PrepareJointOperationV2` or create an execution entry point. WP-M0–M2 permits
installed controls and non-scored rehearsal; scoring remains disabled.

## Ownership and interfaces

The C++ value library owns support-region enumeration, directed contact
proposals, full grasp binding, five-visible-box beam selection, deterministic
multi-start IK, task-space constrained motion, timed route sampling and the
absolute request deadline. JSON and MoveIt adapters are separate translation
units. `decision_core_cli` is a persistent request/response process: static
robot resources load before readiness; scene decoding and every request-specific
calculation occur after the request start timestamp.

Python restores explicitly frozen fixtures, delegates contact quality to the
unchanged perception owner, calls the C++ boundary and the pinned P0-A native
certifier, persists evidence and performs independent audits. Python does not
enumerate placements, select a box, run beam search or solve IK. Contact proposal
coordinates originate in C++; a proposal is never contact-quality permission.

Logical `box.id` identifies a visible item. `pickup_object_id` separately names
the one owned scene object. Only that world/attached object may be replaced in
private phase scenes. Existing cargo remains immutable. Future beam states and
synthetic cumulative fixtures never publish observations or cargo commits.

## Frames and dimensions

| Consumer | Coordinate frame | Height semantics |
|---|---|---|
| `SceneGeometry`, `PlacementRegions` | container, absolute | Support face and hull bounds are absolute Z; measured WDH fields are sizes |
| `GraspPoseBinder` | box-local and world | Contact XYZ is relative to box centre; the full box-from-tool transform is separate |
| `Opening`, carry guides | opening-local derived from container | Opening normal/UV axes come from the frozen scene, not a hardcoded base translation |
| `SceneOwner`, `MotionAdapter` | world | FK and Jacobian errors share the world frame; raw joint winding is retained |
| Offline input adapter | declared frozen source | 2.01 m archive ceiling; no substitution of the current 2.117 m deployment roof |

The nominal settled footprint determines support. The adapter checks the
surface and volume identity, then binds each versioned retained box to the
original MoveIt scene. Only voxels with evidence source 5 (cargo model)
explained by those boxes leave the raster blocker list. The same input carries their exact oriented collision
boxes. Settling and release check these independently of sensor obstacles,
inactive cells and unknown space. Carry guides use enclosing bounds. The
native scene and the captured CDR stay unchanged. In measured simulation the kernel admits a set of gaps for each
placement before trimming the beam. Each gap must clear the release hull and
occupied volume with the existing conservative envelope. Check reach and
contact binding at that gap. Reject an empty set. Nominal settled volume is checked too. The adapter retains the
pinned hull margin (one observed raster cell by default) and 30 mm top clearance.
Measured inputs carry the packing owner's minimum contact ratio. The C++ kernel
and SelectedPoseAdmission use the same [horizontal contact](placement.md) rule.
Every part of a stacked footprint needs known surface or independent
clearance evidence. The optional `clearance_columns` rectangles carry the
snapshot identity and minimum clear container Z derived from model projection
and sensor free cells under the [stacking contract](placement.md#stacking).
They supply known area without contact, XY proposals or new physical layers.
For continuous support, their minimum clear height can raise the proposed
bottom locally, even where the column and the bearing patches are disjoint. Under the default native policy a lower
face contributes known area only. Only faces at the bottom within 1e-9 m
contribute contact area. See the [continuous policy](#continuous-support-wire-contract)
for the optional settlement interval. Higher faces refuse the pose. A strict majority guarantees centre
support, so the kernel rejects policies at or below one half. Inputs without
a contact policy retain full coplanar support. Neither rule changes the raster
or certifies physical flatness.
Raster run-length encoding is exact: unknown/inactive volume
cells remain blocked and unknown support cells are not filled. Hull arithmetic
uses at most 1e-12 m comparison slack, stricter than the existing hull kernel's
1e-9 m representation tolerance. This does not alter the raw collision gate.

### Lookahead geometry

Only the current observation can authorize the next placement. Deeper
branches predict nominal top heights with the surface XY origin and pitch.
They remove the old surface on touched cells, preserve higher surfaces
and add only complete cells inside the nominal box top. Forecasts use
the first admissible contact's collision shape when supplied. Geometry-only
inputs without a payload shape use nominal bounds. A different winning
grasp can change the actual retained envelope. D08 compares complete XY
extents with the next footprint in both orientations. Voxel Z alignment
plays no role in that preference. A fresh snapshot replaces every
prediction on the next request.

### Vertical motion in the observed simulation

For single-box packing, divide the proposal budget among support heights
whose summed patch area can meet the measured contact threshold. The exact
union still determines admission. Scan centers from deep to shallow along
container X. With partial support and wrist reach enabled, keep the deepest
bindable pose per footprint-wide Y lane and sample fallback depths at least
a quarter footprint length apart. The beam preserves distinct depths within
each footprint orientation because wrist reach alone cannot establish entry IK.

For a single observed box with the adaptive policy, prefer the lowest support
height first. After the existing raised-entrance, exposed-area and peak-height
comparisons, prefer deeper centers. At equal depth, fill a pocket extending
past either projected opening post before occupying the doorway corridor.
Project the aperture into container Y using the supplied opening transform.
Then multiply measured support ratio by one plus the remaining
same-level footprint area in units of this box's area. Use the union of the
other admitted, grasp-bindable footprints in the bounded batch, excluding
those that intersect the selected footprint's touched cells. Duplicate
headings and overlapping samples count only once. Break ties by support ratio,
release-edge count and entrance volume. Quantize both dimensionless scores to 1e-6.

For an observed single box, reserve clear releases before applying the
configured packing order within each group. A release shares a boundary
when its frozen collision envelope and a retained collision box overlap in
Z and touch the same raster cell in both X and Y. Count each such neighbor
once. Use the best admitted contact and gap for the beam representative.
Keep the footprint and depth coverage rules when trimming the beam.

For a representative with no clear binding, try moving its release face
to the adjacent raster edge. Combine X and Y shifts at corners. Each shift
repeats settlement, support, gap, contact and wrist reach checks. A clear
shift takes its parent's quota slot, leaving other lanes and depths intact.
Keep displaced originals if capacity remains. At dispatch, check each
concrete contact and gap again. Give each directed pose its first clear
binding before trying one binding at each pose with only shared releases.
Then retry clear bindings before shared ones. Preserve contact rank and
gap rotation within each pass and keep the complete guide ladder per job.
Without a raster, retained cargo or adaptive gaps there is no reservation.
The count adds no padding, changes no cell and reads no later map.

This ranks options on the observed floor and on stacks alike. It uses no
future arrival, preferred wall, absolute height or box count from the scene.
The proxy gives no guarantee of a future route. No choice bypasses motion,
certification, unknown-space or support checks. Multi-box lookahead and
historical `replay_first_attempt` requests retain their original depth order.
Replaying a frozen `decide` request exercises current packing policy.

After a blocked LiDAR approach, the same `top_fresh` policy can propose
a measured-joint wrist turn. Prefer a view covering the whole deficit,
then one projecting at least the deficit divided by remaining views.
Only fresh measured returns count towards acceptance. The number of
executed views, time limits and motion validation stay unchanged.

One Prepare deadline covers the complete search. The kernel rotates eligible
gap and placement pairs across contact ranks. The nominal guide uses
150 mm entry, 250 mm preferred retreat and 150 mm crossing relative to
release, subject to the existing low-clearance alternatives. Each adaptive
profile instead specifies crossing above the settled pose and entry and
retreat above release, along the container's positive Z axis. The crossing
may lie below release. Profile entries and retreats must each be at least
20 mm. Request two to eight distinct release gaps in (0, 50] mm. Each
height must pass admission. The installed profile includes 50 mm as a
candidate. Only historical offline requests can omit the entire policy.

Adaptive `decide` uses `contact-scene-prefix-v2`. The original box and
contact indices identify one pickup, strict alignment and loaded scene
within a single request. Contact rank can change after reach and release
filtering. Every job builds its own placed scene. Each guarded lift owns
a fresh departure monitor. The deadline owner reserves storage for the
retained scenes until the request leaves search.

Prescreen pickup approach, contact and lift once per successful contact.
Each later eligible guide, including across placements and release gaps,
receives copies of all three probes and accepted raw branches and starts
carry IK with the lift seed. Only actual probes count toward endpoint work.
A completed pickup failure ends just that binding. Interrupted searches
cannot establish a prefix or rule out the binding. The full route still
requires synthesis, timed validation and certification. First-attempt replay
and legacy search keep their guide order and prescreen each attempt independently.

The charged 44-request replay of `p0_capacity_10r.20261219_225914_3afecef8`
retained 36 legal drafts with both the integration baseline and prefix reuse.
The experimental contact-rank plus eligible-guide-ordinal order retained 33,
losing R06/3, R09/3 and R10/3. Keep the full guide ladder within each binding,
including the centered and cargo guides. The scheduler version belongs to
result evidence and leaves the search configuration digest unchanged.

For adaptive requests the selected binding exposes both
`world_from_settled_tool` and `world_from_release_tool`. Their translation
difference must equal the chosen gap along container Z. Preserve orientation.
The policy digest and `chosen_vertical` accompany the route through admission,
refresh, issuance and execution. Only a fresh observed settlement can finish
the cycle. See [simulation policy](live_decision.md#vertical-policy).

## Safety and certificates

Submitted scenes fail closed on stale identities, malformed ACMs, any blanket
tool/arm explicit or default allowance, and duplicate world/attachment IDs.
The [collision policy](collision_policy.md) rejects any reported robot
link–link contact, even at zero depth, across all 34 checked S20 pairs in
simulation and hardware validation. The 14 fixed tool assembly exemptions
remain in force. The 1 mm numerical allowance for world and attached-body
contacts cannot authorize self-contact through a signed distance receipt
or a support declaration. All 24 movable tool–base/link1..5 pairs also
retain a signed minimum distance >=0 m. Planning states reserve at least
2 mm (the default). No online ACM repair is allowed.
Endpoint, geometric and timed checks share one `clearance::StateBounds`
per scene owner. The first bounded query measures exact signed distance.
Later checks can prove the margin from enclosing geometry or motion since
a positive finite exact measurement. Inconclusive proofs, multiple attached
bodies and mismatched margins require exact distance. A bounded margin
change discards the proof. Exact audits bypass it. A raw margin failure
takes priority over a scene collision. The online receipt reports a
`raw_signed_lower_bound`. Only the exhaustive audit reports a global minimum.

Loaded motion uses task-space waypoint projection with deterministic numeric IK.
The primary seed, explicit alternative seeds, raw winding and finite failures
remain visible; failed numeric attempts are not infeasibility proofs. Empty
alignment may try bounded joint-space alternatives. Loaded motion never falls
back to unconstrained joint-space rejection sampling.

Loaded interpolation is certified against the box normal, including the full
tool-box transform. Each interval uses an angular Lipschitz upper bound and
adaptive subdivision; inability to prove <=10 degrees refuses the interval.
Stop-to-stop quintic timing preserves the geometric joint interval, with
continuous velocity/acceleration bounds and samples spaced <=10 ms.

A C++ draft cannot return `PLAN_READY`. The shadow owner stops search, calls the
unchanged P0-A `validate_route_node` for all six legs, binds the exact captured
request/response bytes with SHA-256, and rejects late or mismatched results.
Independent replay rechecks controller interpolation, box tilt, raw signed
distance, selected endpoint FK, phase payload geometry and unchanged world
objects. A valid route for a different selected box/pose is not an accepted plan.

## Deadline and evidence

The absolute request start can be passed from the outer adapter so decoding,
contact evaluation and scene update cannot restart the ten-second budget.
Certification reserve derives from sparse/dense pinned-service measurements;
the frozen search configuration records the value and evidence rule. Search
workers are joined before certification. Timeouts discard pending sequence IDs
and stop owned work; no late response is adopted.

Search-owned wire/sample storage reserves remain within 2 GiB. Peak RSS is a
separate measured quantity, not equated with reservation accounting. The response
cap is 40 MiB. Replay-critical CDR is persisted losslessly with Zstd; manifests
commit only after payload fsync. Per-box state advances only after a verified
certificate and durable checkpoint. Audit work is reported outside response
latency; it never supplies hidden planning work.
The response boundary is the durable decision manifest. A separate completion
receipt observes its publication after fsync and includes final JSON construction
in elapsed time. Later audit and instrumentation time are reported separately.

## Qualification scope

Installed adversarial controls and the tiny isolated six-leg motion fixture
qualify module boundaries. They do not establish real-workload ten-second
completion. The latest non-scored inputs03 diagnostic stopped at the reserved
search deadline before completing a route. Its failed inputs and stage timings
remain in the evidence index. Five single-scene and paired ten-box scoring,
loading-rate parity and production integration remain unqualified in WP-M0–M2.

### Continuous support wire contract

For `continuous_plane_contact_v2` the Python adapter owns segmentation
once per lease. Both admissions use the same disjoint rectangles, measured
owner, layer ID, physical height at the source column and fit diagnostics.
Native upper faces remain container-absolute. Invalidated columns retain
their native blocking face without bearing authority. Floor-only rectangles
cannot complete elevated coverage. Quotas and alternative-footprint scores
share a physical layer across local altitudes. Count the union of alternative
footprints outside the selected shadow once. Scan and release corrections
use the same maximum of intersecting native faces, clearance requirements
and nominal and collision tops within the physical ceiling plus settlement
allowance. Test blocked volumes over the entire reachable vertical band.
Each accepted layer supplies the minimum and maximum nonnegative drop over
its contributing patches. Filter adaptive gaps against the combined ceiling
before scheduling. An empty filtered set rejects the pose. Hypothetical tops have no v2 measurement authority.
The scene carries the collision identity and a separate elevation digest.
