# 2026-10-02 -- ST09-I production integration (generation 2)

- historical_status: in_progress
- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I
- base_revision: 5f56ba0d76acff2a6255030a30c5fab2e5b13097
- started_at: 2026-10-02T16:57:59+08:00
- completed_at: n/a
## Summary

Integrate the accepted ST09 A-E components (merged by reviews into the
prepared base 5f56ba0d) into one admitted production route in worktree
`/tmp/elfin-st09-converge-i` (branch `integration/st09-converge-i-prep`):
package `st09_contracts`, wire placement -> measured attachment ->
directed q-graph + MoveIt edges -> authoritative certifier -> async map
revalidation -> typed execution -> release/integration/map publish ->
retreat/return through the unified SelectPlacePathV2/PlanMotionV2
surface, delete the production geometric/seeded-joint/independent
Cartesian-OMPL bypasses while preserving MoveIt-internal edge
generation, pass the offline + real mock-controller whole-chain gates
with measured cancel/hold, and complete the non-scored three-box M3
(carryon,standard,carryon) on exclusive domain 7.

## Requirement

Dispatch thread 2026-10-02_1643_st09-i-production-integration-claude-g2
(generation 2, dispatch_ready yes): frozen plan sections 4/6 + dispatch
post. Out of scope: scored INTEGRATION, QP branch, ST09-R material.

## Changed

Commits on integration/st09-converge-i-prep (worktree
/tmp/elfin-st09-converge-i): 9528c17 (package st09_contracts) ->
63c2c99 (executor pure-execution) -> 9e45b00 (delete the selection/
generation bypasses, migrate the surface) -> 2cf2587 (mock whole-chain
harness + live-run hardening).

Delivered: st09_contracts is a colcon package (overlay-only import +
digest parity pinned); RouteProducer composes the admitted route behind
SelectPlacePathV2 (D snapshot bridge + measured attachment from the v2
grasp, B graph/search/planner under the frozen budgets, C certification
via a real MoveItStateValidityAdapter + pre-send revalidation, complete
typed joint_path legs); the executor is a pure executor (cartesian/
pose_target specs refused with SEGMENT_GENERATION_REMOVED, zero
submissions); the legacy selection (trajectory_selector,
path_candidates, place_path_planner, place_selection_client, Section A,
build_place_legs_v2, waypoint place legs) is deleted with v1 surfaces
kept as named refusals; BuildMotionSequenceV2 pick returns MoveIt-built
timed legs; the place cycle executes route legs with descend ->
release -> retreat/return; motion_occ drops its in-process paths.
Suites: planning 648, gazebo 198+3, packing 127+1 standing exemption,
perception 1068+1 pre-existing, A 29 / B 140 / C 19 / C0 69 / D 40 /
E 11 / I 31 offline all green. frame_interfaces F12/F13 sources
rewired to the new owners; F-row proofs stale pending re-emission.

## OPEN (blocks S5-S7)

RESOLVED 2026-10-02/03 — S4 positive achieved @ 078c007 on
integration/st09-converge-i-prep:

- ROOT CAUSE (phase 1, 3x controls with digest-verified scenes): the
  certifier's AttachedCollisionObject omitted object.header.frame_id,
  so the link-relative T_tcp_box was interpreted in the planning
  frame and the payload was certified INSIDE the pedestal (world
  origin, depth 0.2) -> fraction 0.000 on every carrying sample. The
  duplicate-waypoint and scale hypotheses were eliminated (no-payload
  variants reach fraction 1.0 at 656 waypoints). Both attach
  constructions now share build_attach_scene (link-relative default,
  construction-time refusal of nonzero pose in a foreign frame).
- Certification is now the C++ ValidateRouteV2 batched service
  (original joint states, frozen per-load-state full scenes, JTC-
  consistent Hermite sampling, per-sample collision, per-leg distance
  — a GLOBAL mesh distance query costs ~150 ms host-measured, denser
  cadence alone busts the frozen 2 s budget while collision checks
  are sub-ms).
- RELEASE POLICY (user-locked 2026-10-02): descend ends with the box
  bottom RELEASE_DROP_M=0.05 above the support; release = vacuum-off
  rigid free fall. Certified trajectory is contact-free; allowed
  pairs only suction seal + bolted base; SupportContactJudge deleted.
  Landed quality measured post-release (err_xy, perceived-vs-actual z,
  height map vs GT) — M3 attribution measurements, not chain gates.
- Fresh-map admission: revalidation fetches live mapper state
  (GetCargoMapStats + last_acquisition_stamp_ns, new srv field) over
  the latched grid; the surface records are scene-basis stamp-0 by
  contract so freshness comes from the mapper.
- Reason-loss fixes en route: _reject was UNDEFINED in place_service
  (NameError killed the whole selector node; a bad geometry hash
  surfaced as a 150 s client timeout); _select_v2 now also wraps the
  boundary so no callback exception can kill the node.
- Tests: three strict xfails lifted to positive (route end-to-end on
  mock controllers incl. observation->placement->select->6 legs;
  named GEOMETRY_IDENTITY_MISMATCH refusal in ~11 s; bounded
  in-flight cancel). I 29 passed/4 skipped; A,C0,D,E 149; B/C 159;
  planning 648+171 all green @ 078c007.
- Environment lessons: two stacks on one domain make FastDDS route
  services nondeterministically (kill standalone stack before pytest);
  rclpy call_async futures need a spinning executor in probes; mapper
  freshness window is 0.20 s (request stamp must be call-time).

Remaining: admission digest binding + release verify-then-commit
(#17 tail), acceptance matrix incl. map 6-condition/startup 3x2/
performance (#18), P3 wiring (1.35 m prior, PD 5794448, caller
checklist, BuildMotionSequenceV2, launch unification) (#19), then
S5 (M3 runner + driver events; post-release observation height must
derive from the ACTUAL landed box depth, not a constant), S6 (freeze
+ M3 session), S7 (close).

SCOPE REFOCUS 2026-10-03 (user directive): the mock's ONE purpose is
running the complete chain; no defensive gates without a live failure
or chain semantics behind them. The binding/tamper-negative farm from
#17/#18 is CUT; startup 3x2 moved to a one-time S6 pre-freeze record.

TWO-BOX FULL LOOP (2026-10-03, evidence revision d479492): the
complete packing loop runs end-to-end on the live v2 stack over mock
controllers, twice per run, with the revision handoff (from the
committed evidence, identical across runs): box1 select@5 -> land
commit@6; box2 pre-obs@7 -> select@7 -> land commit@8. (The earlier
"2->3->4->5" was a different, standalone run — not this evidence.)
Chain: goto pick pose -> synthetic detection via the stack's own
current_box/detection surfaces (the perception FRONT end —
spawner/YOLO/tracking/authorization — is stubbed) ->
BuildMotionSequenceV2 pick legs -> execute (vacuum attach on the
TF-measured grasp) -> fresh-map observation -> ComputePlacementV2 ->
SelectPlacePathV2 (7 certified legs; the selected slot is the test's
near-opening stimulus — the mock map's own candidates are all
PRIOR_UNREACHABLE) -> execute -> typed vacuum off (state-machine
detach confirmed; no physics in mock) -> post-release observation
(synthetic cloud at the PLANNED slot; floor_z + actual box depth) ->
return. Production fixes across 751129f + d479492 (each with its
live symptom).
CORRECTION 2026-10-03 (self-audit): the earlier "I 29p/5s including
the loop" claim was WRONG — in BOTH full-suite runs the stack never
reached READY (every server peer WRONG_OVERLAY(path), 180 s budget)
and ALL five whole-chain tests skipped; the 29 passes were the
offline tests only. RESOLVED same day @ d479492: the offline test
modules' sys.path.insert(0, src/luggage_planning) flipped the
in-process package resolution off the install overlay and the
in-process probe's module provenance was rejected by every node
(inserts are appends now). Running live IN SUITE then exposed four
more real defects, all fixed in d479492: scene leaks between selects
(stranded frozen payload ATTACHED + leftover planning-added released
box; reset_scene at the service boundary), GetCartesianPath whole-
turn branch flips (edges unwrap the response; excursion judge is
angular), sampler-miss NO_FEASIBLE retries (bounded), and a
latched-surface republish race (CAS consumers read the authoritative
GetCargoMapStats revision with catch-up). Final state: I 34 passed /
0 skipped — THREE green suite runs at the SAME final revision
(irun15/16 consecutive + irun17, ~166 s each, identical revision
series), evidence + corrected SUMMARY repo-committed under
docs/status/evidence/frame_migration/ST09-parallel-I-d479492/s4-loop/.

S4 VERDICT (user review 2026-10-03): S4 functionality PASS; S4 test
authenticity PASS; S4 evidence attribution corrected (re-homed to
d479492); S4 physical placement NOT judged at this stage (Gazebo M3).

P3 (2026-10-03, commits d585a63..c31d522): PD merged, atlas resampled
+ rebound (urdf_hash 22ed00b5, NPZ byte-identical deterministic —
SHA-256 record in evidence), 1.35 m prior removed, slot stimulus
deleted (placement's own candidates carry the loop; box 2
non-overlapping on revision 7). AUDIT FIXES (user review of d585a63):
(1) atlas_prior now queries the MEASURED TCP targets from
_expand_targets (grasp yaw deviation, eccentric XY, tool rotation
composed in), unreachable only when EVERY allowed target is
sampled-unreachable — the box-centre + hand-offset Z query is deleted;
(2) seeded_order.reverse() removed; ordering is an explicit frozen
contract (EXECUTABLE_FIRST_ORDER: atlas buckets, distance-to-opening
ascending, ties by descending placement index; per-candidate budget
slicing evaluated and REJECTED with data — a complete build costs
~6-10 s of the frozen 10 s; doomed-edge re-attempts stopped by a
search-level failure memo instead); (3) evidence strengthened (NPZ/YAML
SHA-256, build commands/stats, identity fields, paths); (4) the
avoidance claim narrowed with causal artifacts (per-box landed
footprint cells from the FLAT row-major surface.state, zero-overlap
assertion). Tail: deploy_asset_stack smoke recorded (plan-only
validity True on the mirrored scene), seven-caller audit (live path
typed-only; v1 fallbacks dead under frame_runtime = cleanup debt),
P3-SJ created as an independent pre-hardware task (ServoJ 60/20/20
deg/s2, 20 ms, wrist 0.50 rad, digest equality, 11 reason codes,
shared singularity model, read-only audit first — full spec in the
task). Verification: I 34p/0s x2 consecutive (204 s/183 s) + standalone
loop runs, B 140, PD 42p/2s, A 29, C 19, C0 69, D 40, E 11, planning
648+171.

Remaining recorded risks (P3/M3 scope, not S4 work): OMPL sampling
repeatability under the frozen 10 s budget shared with bounded
rebuilds; EXECUTABLE_FIRST ordering may occupy opening-adjacent cells
— the three-box capacity acceptance at M3 (S6) is the check; wrist-rig
geometry margins (aperture y limits vs the ~0.6 m rig offset, derived
from contact positions, not verified against the URDF) are TEST
constants, not planner knowledge; B's 140 includes 2 contract tests
rewritten for the twin-at-actual-endpoint semantics and an honest
FakeEdgeBuilder.

S5 (2026-10-03, 4034111..5ef7b9a, evidence
docs/status/evidence/frame_migration/ST09-parallel-I-s5/): acceptance
unified to a strict N-box judge (3-box = same 11 stages + physical
gates + session chain; raw acquisition stamps + event_seq; the shallow
variable extractor demoted); deployment-scene Gazebo bring-up green
with a synthesized SIM pickup-observe pose (fixed T_tcp_camera
conversion, offline-IK, SIMULATION ONLY — deploy site file stays
valid:false; dsim2 gates pass on real spawned boxes); gz-flavour
deploy-sim atlas cell built on the live stack (urdf_hash 689838e5
verified via rclpy param client + production hash fn, never CLI print
text; all four NPZ byte-identical to the mock cell; explicit
atlas_runtime_config loads strict-clean, implicit path refuses — the
blocker's live proof); M3 three-box driver + hard-deadline runner
(finalize-after-commit, atomic unified-schema evidence, streaming GT
pose reader ~53 Hz with pre-release positive-sample precondition).
The S5.6 single-box smoke (8 preserved failure runs) drove three root
causes out: the driver needs scene_tf passed to it too (it silently
ran the SIM scene), the whole session must resolve from the install
overlay (src provenance = WRONG_OVERLAY), and _home_arm's world-X
pre-filter + the unbounded aperture prism misread the mirrored pickup
observe as inside the opening. The semantic chain stall (ultralytics
CLIP AutoUpdate when the vendored clip is unimportable) is root-caused
with an ops fix pending.

S5.7 MOTION-GENERATION CONVERGENCE (user directive + approved design
docs/architecture/motion_generation_convergence.md; rulings: carry-exit
named-refusal first, pick certification in scope). Landed 1-3 of 6:
(1) the ad-hoc place_exit builder and its two execution exemptions are
deleted — the exit is the certified route's retreat/return legs and
the post-place observation goto; dead lift/probe constructions removed;
(2) four-zone container-local taxonomy with a DERIVED corridor depth
(wall + camera envelope + margin) and UNKNOWN refusing on missing
identity under frame-runtime; (3) ValidateSelectedRoute replaces the
cartesian probe — the selector re-verifies the selected certified
route (digest/scene identity/2*pi-wrapped start state/map
admission/fresh full re-certification) and returns per-leg trajectory
digests the driver must match (certify A, execute A); verification
failure refuses the placement, the excluded re-select loop is deleted.

USER LOCKS 2026-10-03 (3 points) + S5.7-4..5 + S5.7-3b LANDED
(d006507..7ed74c3):
- LOCK 1: zone renamed outside_container — the corridor derivation
  classifies the TCP relative to the opening only, it NEVER authorizes
  a bare named-pose motion; the v1 GoToRobotPose portal wiring is S5
  debug-only and GoToRobotPoseV2 must replace it before formal
  single-box acceptance.
- LOCK 2 closed (S5.7-3b @ 2cfc4c5): the verify->execute window is now
  generation-checked. PlanMotionV2 goals carry (route_digest,
  certification_id, admission_map_revision); the pure executor checks
  /trajectory_selector/check_execution_admission before the first
  controller submission and again for EVERY leg (mechanical liveness —
  the certifier side owns the verdict; missing service fails closed).
  Producer gates: ADMISSION_UNKNOWN (peer restart), superseded
  certificate, identity change, map regression, corridor-affecting
  advance or unavailable latest map; an advance touching no route edge
  stays LIVE with the new revision recorded. verify_selected promotes
  the fresh certificate to the selection's live admission id; drivers
  stamp every executed place/observation leg.
- LOCK 3: verify map admission is fail-closed on the LATEST map —
  failed/absent stats fetch is the named MAP_STATUS_UNAVAILABLE (never
  a fabricated revision 0 masquerading as MAP_RESTART, never the
  selection-time snapshot); four-case producer semantics pinned by
  tests named no-stale-fallback / revision-advanced-allows /
  corridor-affected-refuses.
- S5.7-4 @ 13cf971: explicit LoadState.UNLOADED certifier admission
  bound to the canonical UNLOADED_ATTACHMENT_DIGEST (a missing record
  under CARRYING stays ATTACHMENT_MISSING — never silently unloaded);
  PICK LADDER NOW CERTIFIED (fresh-snapshot unloaded scene + the full
  certifier through the same ValidateRouteV2 adapter inside the build
  call; CERT_* refusals named at the service boundary, never degraded
  execution); ObservationPolicy promoted into cargo_view_sequence
  (policy-owned target, in-frame visibility prediction,
  MAX_OBSERVATION_VIEWS=2, second view still decided post-integration);
  PlanObservationRouteV2 on /trajectory_selector — the producer
  converts camera->TCP offline (rigid transform verified at two
  configurations), builds the MoveIt edge, gates identity + fail-closed
  map admission, and returns a COMPLETE certified joint_path under the
  UNLOADED admission; the cargo_map aim pose_target construction is
  deleted — candidates move through the certified route.
- S5.7-5 @ 7ed74c3: offline semantic chain via ONE shared CLIP vendor
  (main-workspace src/luggage_perception/vendor per user amendment —
  no per-worktree copy; launch semantic_clip_vendor_dir +
  semantic_model_name ABSOLUTE checkpoint path + YOLO_AUTOUPDATE=false;
  clip.load download_root-patched so NOTHING reads or writes
  ~/.cache/clip — live-verified with the cache deleted, backend up in
  ~2.2 s; the smoke07 stall was ultralytics' pip git auto-install of
  CLIP — GitHub unreachable from this host — plus the bare-filename
  weights download fallback, both now structurally gone; runner fails
  closed on missing vendor/weights + semantic_require_backend:=
  bbox_fill; illegal require names and stub fallbacks pinned to never
  match). Legacy locks: _fixed_slot is a test fixture (typed chain
  refuses FIXED_SLOT_TEST_ONLY; slot_source=test_fixture recorded),
  world-X zone guess only for non-frame-runtime callers, and
  place_only_eval_driver has no import edge (source-scan test).
S5.7-6 PRE-WORK ROUND 2 (user locks 2026-10-03 third batch; commits
587723c + 2c34baa):
- FROZEN CANDIDATE-OWNED PYTHON DEPS (587723c): ~/.local deps are NOT
  pinned system dependencies (fresh HOME -> ImportError). deploy_
  python_deps.sh bootstraps the closure (torch 2.10.0+cu128,
  ultralytics 8.4.6, sympy, torchvision, triton, typing_extensions +
  15 nvidia cuda dists, 6.7G) into <ws>/pydeps-frozen — the loop runs
  the real positive proof each iteration and copies the dist owning
  the reported failure, so it can never under-copy; per-dist
  RECORD-based tree digests in the manifest. Segmenter-scoped wiring:
  prefix on ITS PYTHONPATH + PYTHONNOUSERSITE=1 + cuda lib dirs on ITS
  LD_LIBRARY_PATH only (frozen numpy must never leak into rclpy
  nodes); named SEMANTIC_PYDEPS_MISSING; runner pre-checks DEPLOYED
  .json. verify_semantic_offline.sh = the FINAL positive: fresh HOME +
  PYTHONNOUSERSITE=1 + dead network + hidden source vendor ->
  construction from allowed prefixes, torch.cuda True from the prefix.
  En-route finds: nvidia cuda dists must copy upfront (DT_NEEDED
  loads never raise ImportError); single-file modules and .libs
  siblings; stale-system symbol conflicts (sympy) freeze the prefix
  version; and af942ca had committed a broken ']' into the runner
  (now bash -n'd).
- ATTACHMENT LIVE-STATE + PHASE TRANSITION (2c34baa): certificate
  scope and live state are separate gates. Place routes start in the
  carrying phase; TransitionAdmissionPhase on /trajectory_selector is
  the explicit release boundary (CARRYING -> release side effect ->
  detach confirmed + evidence -> UNLOADED ACTIVATED -> retreat).
  Carrying legs need the carrying phase + a valid digest-matching
  measured record (ATTACHMENT_LOST / ATTACHMENT_INCARNATION_CHANGED);
  the 10 s window is the acquisition->PLANNING bound, NOT re-applied
  at execution; live payload loss is the vacuum feed gated by the
  DRIVER before each carrying-leg submission (PAYLOAD_LOST; absent
  feed = no-signal). Unloaded legs need the completed transition
  (PHASE_TRANSITION_REQUIRED). All four user negatives pinned by
  named tests; stale carrying claims after transition refuse
  PHASE_STATE_MISMATCH.
Verification: live mock-stack I 64p/0s (full loop with transition +
gates LIVE), planning 648p, C 24p, gazebo 229p/3s.

S5.7-6 PRE-WORK (user locks 2026-10-03 second batch; commits
af942ca + e15c726 + 4ef6de4):
- SEMANTIC ASSETS INTO THE OVERLAY (af942ca): the S5.7-5 shared-vendor
  main-workspace path was overruled (breaks isolated install + frozen
  candidates). Vendor 353M + yolov8s-world.pt are package contents,
  colcon-installed to install-st09/<pkg>/share; launch resolves via
  package share on EMPTY flags with named SEMANTIC_VENDOR_MISSING /
  SEMANTIC_WEIGHTS_MISSING; acceptance manifest semantic_assets
  (weights sha256, vendor tree sha256 LC_ALL=C pipeline, pinned
  user-site deps); scripts/st09_i/verify_semantic_offline.sh proves
  the whole rule in one run (source vendor hidden + no ~/.cache/clip +
  dead proxies -> overlay-only construction, load paths under
  install-st09, manifest match; evidence semantic_offline/). The proof
  exposed two REAL defects: ultralytics 8.4.6 + torch 2.10.0+cu128
  live in the USER SITE (fresh HOME -> ImportError -> the forbidden
  silent stub fallback) — require_backend now raises named
  SEMANTIC_BACKEND_CONSTRUCTION_FAILED (node passes require into the
  build); and cmake's stale if(EXISTS) cache skipped the weights
  install (models/ empty until a clean reconfigure — rm build dir).
- PER-LEG ADMISSION LOAD-STATE SCOPE + NAMED SUPERSEDE + BUDGET
  TIMINGS (e15c726): every executed leg claims its own certified scope
  (carrying -> release -> unloaded; vacuum-off digest change is never
  an identity change; carrying scope cannot authorize post-release
  legs — LOAD_STATE_MISMATCH / LEG_DIGEST_MISMATCH); the live
  admission stays single-slot — _promote_selection demotes displaced
  selections so route A's next leg after B verifies is refused by NAME
  (CERTIFICATE_SUPERSEDED = the user's ADMISSION_SUPERSEDED wording)
  at the executor gate before any controller submission; stage
  timings across select/pick-build/verify/observation/admission RPC
  for the PLANNING_BUDGET_EXHAUSTED attribution with NO budget moved.
  Verification: live I 60p/0s, gazebo 219p/3s, planning 648p, C 24p,
  perception 59p/1s.
Remaining (task #43, user's six-step order): GoToRobotPoseV2 (named
joint goal -> MoveIt edge -> certifier -> typed joint path;
scene_revision_at_capture vs live identity) -> EnsureCycleStartV2
(authoritative state read + four-outcome adjudication; carry exit
named refusal) -> delete the last v1 portal goto coverage -> fresh
build/install isolation check -> single-box full chain (all motion
certified + admission-bearing) with GT/measured evidence -> three-box
M3.

## Verification

(planned: tests/st09_parallel/I + A-E/C0 green, affected suites,
clean plain build, verify.sh offline+graph exit 0, one M3 session,
evidence ST09-parallel-I-<rev>/)

## Result

- pending

## Pointers

- `docs/agents/discuss/2026-10-02_1643_st09-i-production-integration-claude-g2.md`
- `docs/agents/reviews/2026-10-02_1652_st09-i-integration-prep.md`
- `st09_contracts/st09_acceptance_manifest.json`
