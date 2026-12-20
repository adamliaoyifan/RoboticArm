# Independent joint decision core

This package implements the frozen `PLANNING_CPP_JOINT_DECISION_MVP_20261211.md`
WP-M0..M2 contract. It is a shadow-only planner, not another execution route.
The fixed P0-A installation supplies the model, ACM policy and native final
certificate. Python owns input replay/evidence and evaluator state; candidate
generation and motion search belong to the C++ library.

`cpp_joint_shadow --phase score` refuses during this work item. Non-scored
`--phase readiness --cert-latency` measures the pinned validator with complete
archived sparse and dense certificate requests. Individual CDR payloads use
Zstd with compressed and uncompressed SHA-256. A per-box manifest is published
only after payload fsync; the cumulative checkpoint follows certification.

Five-box buffering is an explicitly synthetic offline presentation model. It
does not pretend to supply five observed pickup poses or real execution.

Installed `decision_core_cli` is a persistent newline-delimited JSON adapter.
`placements`, `select`, `joint_bindings`, `route` and `decide` execute the C++
library. A draft has no execution authority. `scene`, `fk`, `jacobian`, `ik`,
`tilt` and `audit_route` expose bounded diagnostic boundaries. `CoreClient`
owns the process and kills/reaps timed-out work. All requests use container
absolute placement coordinates and world FK; full tool-to-box transforms are
required separately from the contact offset.

Use only `/opt/ros/humble/setup.bash`, the read-only P0-A prefix and this
package's overlay, in that order. Run with `taskset -c 10,11`, domain 224 and
`PYTHONNOUSERSITE=1`. The shadow CLI verifies effective ament prefixes and CPU
affinity. Test modules are run with `/usr/bin/python3 -m pytest`; they import
installed code and invoke installed binaries. `ctest --test-dir
build-cpp-joint-mvp/luggage_decision_core` covers C++ interval/deadline controls.

`--phase readiness --motion-rehearsal` runs an explicitly tiny isolated fixture;
`--decision-rehearsal-unit inputs03_seed0` runs one non-scored real-input
diagnostic. These are different workloads. Neither substitutes for the frozen
WP-M3 paired campaign. See the status report for failures and unqualified scope.

WP-M2.5 uses continuous quintic timing with bounded velocity, acceleration and
joint-chord departure. Tilt proof covers that same polynomial. Online clearance
queries may reuse a conservative model-derived distance bound; final 10 ms
samples and the pinned validator still check the complete route. Each phase
owns a local payload diff; full scene messages are built after six-leg synthesis.

The real-input rehearsal calls the validator from C++. The direct adapter
requires `rmw_fastrtps_cpp` and captures its actual serialization/deserialization
buffers before Python losslessly stores them. Python never reserializes the
certificate request or response. `retime_route` and `certify_route` are explicit
offline calibration operations, with no execution authority. The calibrated
reserve in `search_config.json` generates the C++ constants and is published in
the CLI readiness reply so Python uses the same remaining deadline.
`replay_first_attempt` captures one previously attempted binding and its phase
scenes for offline failure diagnosis; it cannot call the certification adapter.

For a descending carry toward the outside opening, the core checks the swept
payload envelope against the current scene's `robot_pedestal` boxes in world
coordinates. If they might intersect and the outside footprint clears the
pedestal, it first tries carrying at lift height to the point directly above
that outside target. It then descends to the original target. Both the added
waypoint and the original path remain subject to the same deadline, loaded
collision checks, tilt proof and six-leg certificate. A failed guide leaves
the original candidate available. No pedestal height or world position is
copied from a particular scene.

When the previous retreat ends inside the container, the empty arm first
tries an exit through the measured opening. The orientation comes from FK
at the midpoint of the raw start and pickup-approach joint vectors. The
horizontal target stays within the central 60% of the opening. Direct and
joint-space alignment remain available if this proposal fails. A different
carry guide for the same binding cannot change the deterministic prefix
through pick lift, so a failed prefix is not run twice.

MoveIt may fold a previously placed box's primitive pose into its parent
when exporting a phase. For a single world box with an identity parent in
the input, the exporter keeps the original pose fields if translation is
identical and the unit quaternion agrees up to sign and floating-point
roundoff. The independent audit still checks every previous object and
fixed transform against the source scene in all three phases.

## Adaptive search evidence

Each adaptive `decide` result includes `scheduler_version` and a request-local
`search` object. The planner collects these counters during the search.

- `placements` counts unique container XY centers and directed poses by
  bottom height and yaw at the scheduling boundary. `generated` covers first
  steps returned by lookahead, `admitted` covers placements with binding jobs,
  `visited` covers jobs started and `selected` covers the completed draft.
  `lookahead_expanded` includes expansions dropped by the beam. Raw geometric
  candidates rejected inside the placement generator are outside this trace.
- `bindings` counts available and visited jobs per zero-based contact rank
  and rotated gap slot. A slot can represent different gaps across placements.
- `guides` counts proposals reached, geometry filters, prescreens and routes.
  `endpoints` records actual probes and IK calls by stage and zero-based
  ordinal within a leg. A rescued preferred retreat contributes a probe
  without a terminal failure.
- `pickup_prefix` counts guide retries served from a complete pickup,
  deterministic pickup failures, and the corresponding IK calls and scene
  checks avoided on hits. Restored probes remain in each attempt's evidence.
- `wall_s` includes collision checking within each stage. `deadline_phase`
  records the first observed search cutoff and stays empty otherwise.

## State check timing

Set `LUGGAGE_DECISION_CHECK_TIMING=1` before starting `decision_core_cli` or
`cpp_joint_shadow`. The CLI adds `check_breakdown` to each `decide`,
`replay_first_attempt` and `scene` response, including failed searches and
search deadlines. The decision rehearsal saves the response in
`core_result.json`. Leave the variable unset for performance comparisons.

Each request starts with zero counts. The three rows cover all attempts
and load phases on the dispatch thread. `endpoint` covers IK prescreening,
`geometry` covers path construction and standalone `scene` queries, and
`timed` covers controller samples. The existing `scene.check_counters`
still accumulate across requests for the current scene generation.

Each row counts calls to `SceneOwner::check` in `checks`. A raw joint limit
failure increments `bounds_rejects` and skips collision and distance checks.
`boolean_queries` counts collision queries. Each completed distance decision
in `distance_queries` adds either a `distance_bound_hits` proof or an
`exact_distance_queries` call. `proof_attempts` includes inconclusive proofs
that need an exact query. `tolerant_queries` counts separate contact rechecks.

`check_wall_s` sums elapsed seconds inside the query lock. Its exclusive
parts are `bounds_s`, `boolean_s`, `proof_s`, `distance_self_s`, `tolerant_s`
and `residual_s`. The residual includes state preparation and query setup.
`distance_self_s` measures only the native `distanceSelf` call.
`exact_check_s` measures each whole check that called `distanceSelf`.
It overlaps the other fields and must stay out of the sum.

## Paired free motion in single-case rehearsals

For `--phase readiness --decision-rehearsal-unit inputs03_seed0` (or another
supported single), select `--motion-backend traditional` or
`--motion-backend curobo`. Both require `--motion-source` pointing at the
audited peer checkout or its eight-file archive and `--robot-config` pointing
at the exported front-coarsened-1095 `s20.yml`. Only cuRobo takes
`--curobo-python`, the interpreter for its isolated child. Omitting all four
options selects the built-in traditional solver. The CPU solver uses complete
MoveIt geometry. Only an explicit
backend checks the paired model receipt. The traditional solver needs no CUDA.

The decision core chooses placement, grasp, six-leg endpoints and exact
phase scenes. Only align and carry may ask the GPU for a geometric path.
Both paired modes try 50 mm and 2 mm insets before the original guides,
keep the pickup in the empty alignment world, and close each free leg on
the same prescreened raw joints within 1 mrad before retiming. The GPU
adapter asks for three consecutive carry sections through the outside and
inside door poses. C++ retimes the assembled leg, checks the projected
payload on each plane-intersecting controller sample, proves the loaded
tilt bound and sends the entire route to the pinned P0-A validator.
Any stale response, timeout or invalid binding fails closed. There is no
implicit backend substitution.

The child checks the installed cuRobo pair factory source digest and replaces
that factory only in its own process. It enumerates the same upper triangle
in order with Torch. The worker freezes the imported Python object graph
before reading cases. A separate startup probe uses the model default and
a distant synthetic marker. All case-dependent work remains timed.
The adapter emits each full leg request and one JSON delta per carry
section. Overlay each delta on the parent request to reconstruct the
section request. The phase CDR and native certification CDR are separate
evidence. Use `ELFIN_TEST_CUROBO_SOURCE` to point installed tests at another
copy of the pinned archive. See
[`PLANNING_CPP_DUAL_MOTION_20261212.md`](../../docs/status/PLANNING_CPP_DUAL_MOTION_20261212.md)
for the recipe, pinned sources and failed cases.

The default shadow entry uses the same approach scene, guide sequence and
sampled opening witness as explicit traditional mode. Only the external
solver port is optional. A complete carry requires an in-bounds crossing of
the attached payload at the actual controller samples. The archived pedestal
failure remains a negative fixture. Its three opening guides move inward while
pick, lift, placement, release and retreat targets remain fixed.

### Offline shape-pair reference

A testing build installs `pair_reference` and the read-only
`luggage_decision_tools.pair_replay` driver. Use the frozen readiness arguments
with `--suite T3` and a fresh evidence directory. Each JSONL row binds its
joint vector by index to the corresponding poses file. At each load change,
the inventory records the distance filter and derives the scene’s boolean
self-collision filter and the tool-arm policy separately. Shape indices belong
to that phase. Attached bodies can participate in distance queries beyond
the 24 policy pairs. The production decision entry does no additional work.

### Offline clearance bounds

The testing build can replay T3 with `pair_replay --bounds-reference` pointing
to the frozen T03 first complete trace. The driver checks its manifest, every
input pose, the request and the shape distances. It measures the unsplit cover
and an eight-part cover for the adapter and link 3 against a fresh global
query at each state. Records preserve the individual lower bounds in metres
and their sources. G denotes strict separation, M denotes propagation from
a previous separated exact minimum, U denotes inconclusive geometry and
motion, and X denotes missing shape or motion support. Null means no
positive certificate. The 2 mm margin applies to every required pair. The
probe times the queries separately and never skips its reference call.

The standalone `clearance_bounds_controls` executable runs synthetic checks
without arguments. With URDF, SRDF and a T3 poses file it translates the
unmodified collision shapes through six separation and overlap fixtures per
shape pair. These translations serve only as diagnostic geometry.

### Path distance queries in shadow planning

The first bounded path query in each phase obtains an exact distance.
Later geometry and controller samples may reuse that positive distance
or prove separation from the unsplit shape covers. Every required pair
must clear 2 mm. Inconclusive bounds fall back to the same signed global
FCL query. Multiple attachments always take that exact path. Endpoint
prescreening keeps its own motion-only proof. The stage selection is
independent of timing collection.

An explicit exact query bypasses both caches. A different bounded margin
invalidates both and requires an exact query. Each new scene or phase owns
fresh state, including its attachment and collision permissions. Boolean
collision, contact tolerance and independent certification still run under
their existing rules.

D01 caches a strict lexicographic T15 score key without changing raw scores.
Volume/entrance bins are 1e-7 m³, top area 1e-6 m², heights/XY
1e-9 m. Nearest rounding uses ties away from zero. Nonfinite or int64
overflow scores are refused. The TCP distance uses a 1e-9 m bin. For the same box
and otherwise tied scores, prefer the tool X axis pointing toward the
entrance (container −X) before comparing directed yaw. Rounding distance
alone had previously ranked a colliding wrist first on the A2 replay.
The tool axis resolves that tie. Only motion checks establish clearance.
Equal keys retain insertion order.

D02 retains the best continuation per first box at every depth. When the
beam overflows, the worst duplicate yields its slot. Remaining sequences
keep their score order. A box without a legal continuation has no guarantee.

D03 uses spare slots first for the other horizontal orientation of a
first box, then for another exact first pose, then for continuations.
The two directions of a footprint remain distinct poses. Coverage affects
retention only. The final order still uses the D01 score.

D04 visits different first steps in score order once per contact round.
A first step is a box ID and its exact directed placement. A round tries
one binding for each remaining first step, with the existing guides and
fallbacks for that binding. Only a complete draft can reach the native
validator. A timeout or a failed binding says nothing about untried ones.
The first certified result carries no claim of global optimality.

### Release-distance experiment

The D05 study ran `scripts/diagnostics/s20_release_coverage.py` from
`5ebceac2` with the D01_D04 attempt
directory, a fresh output directory and the two station YAML files. The sweep
uses the fixed S20 chain, each D14 contact set, four headings and virtual
horizontal support levels spaced 100 mm apart. Each level uses 21 depth and
31 lateral samples. CSV counts give the number of contacts inside a necessary
J1 to J6 distance bound at release. Support, scene collisions and IK still
need separate checks. The planner does not load the reach sweep.

When the native model is loaded, the binder checks the wrist at the 50 mm
release gap before applying the contact and placement limits. For a serial
revolute chain with parallel axes 2, 3 and 4, the J1 to J5 vector has a fixed
component along that common axis in the J1 frame. The perpendicular component
is at most the sum of the four projected lengths. Add the last link length
and the position and rotation error accepted by endpoint IK. Other chains
and geometry-only requests leave this filter disabled. A pass only admits
the binding to search. It grants no collision or execution permission.

When a descending outside target overlaps the pedestal in plan view, the
traditional guide can turn at lift height on the side of the aperture farther
from the pedestal. It accounts for the offset of the actual carried envelope.
The path moves over the entry before descending. A low lintel can rule out
this proposal. Direct and vertical alternatives still use the original
endpoint, motion, aperture, tilt and certification checks.

The first placement needs observed coplanar support. Deeper lookahead
can use predicted full cells from earlier placements in the same branch.
The sum of patch areas is an upper bound on supported area, even
with overlap. Exact union and both settled and release collision checks
still decide admission. Grasp-specific envelopes use the full obstacle set.

For equal predicted loaded volumes, even with one visible box, the
selector ranks a nominal top above the opening centre lower if the box
extends into the first quarter of the container. This proxy uses the
opening frame from the scene configuration. A higher stack remains admissible and can still win on
volume. Beam capacity can drop a lower-ranked feasible continuation.
