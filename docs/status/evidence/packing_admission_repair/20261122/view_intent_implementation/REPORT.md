# Bounded startup intent: qualified portal and installed runtime behavior

Product commit `4c09adb5a5a023c94f4540e492bc7a4d3c55abf4` implements a
sensor-aware choice for the existing startup observation. Generation8 completes
its scoped engineering gates. It does not establish actual observation gain,
prepare success, whole-cycle acceptance or capacity. Original deadline remains
2026-11-22T07:55:05+08:00; historical failures and resource deviations stand.

## Evidence supporting the change

The earlier finite prediction omitted aperture clipping. Geometry controls now
require each sensor's ray to cross the calibrated open polygon between its own
origin and the target. Centre crossing, frame/tangent rejection, endpoint and
reverse cases, rigid transforms and malformed geometry are covered. A transformed
edge tangent initially passed because WORLD translation roundoff was omitted;
the failure is retained and the arithmetic bound corrected. This is numerical
degeneracy handling, not a physical clearance change.

Exactly the existing generation7 poses and sensor masks were reclassified; no
new pose, IK or native request was made for portal qualification:

| Intent | Predicted unknown floor /228 | Predicted unknown volume /4152 | Paired gate | Prior guarded route |
|---|---:|---:|---|---|
| baseline |119|3227|reference|reference|
| half-plus, centre aim |178|3704|pass|pass|
| half-plus, eighth-down aim |187|3065|fail:volume loss|not requested|
| half-centred, centre aim |158|3497|pass|pass|
| half-centred, eighth-down aim |171|2740|fail:volume loss|not requested|

These remain predictions under own collision meshes, public furniture and
portal geometry, not measured visibility. Counts do not imply set dominance;
the complete gained/lost masks are retained. Real clutter, materials, sampling,
unsupported public shapes and own sensor-housing primitives remain model limits.
The native safety checker includes complete geometry independently.

## Runtime ownership and behavior

The immutable initialization context retains the snapshot already captured on
the observed-only VALID path. BUILDING carries no invented snapshot;
declared-empty carries neither an observed snapshot nor epoch for this purpose.
The driver moves its existing before-view scene read before selection, without
adding a map/scene RPC or hidden mutable driver state.

Only explicit RGB-D+LiDAR and complete observed-only evidence enable the selector.
It checks scene/geometry/config/epoch/surface-volume identities and samples only
active unknown voxels. Integer lattice stride increases until the bounding grid
has at most1200 targets; sampled iz=0 targets form the floor subset. Cell centres
are container-absolute coordinates transformed through the active scene to WORLD.
Known free/occupied are not information-gain credit and are never rewritten.

Four fixed intents comprise the full-opening baseline plus half-standoff centre,
plus-quarter-width and minus-quarter-width origins aiming at aperture centre.
Each uses at most one local measured-state refinement, actual joint bounds and
independent FK. Alternative nonconvergence excludes that hint, not physical
reachability. Baseline nonconvergence retains the original sole native-IK path.
Candidates must strictly improve floor counts without decreasing volume counts;
ties use volume, measured-start travel and fixed order. Unsupported optional
models/no gain keep baseline with a reason; malformed identity refuses.

Input loading, refinement and visibility prediction share the existing10s native
IK allowance. Expiration records partial progress and refuses before another RPC.
Only the selected proposal reaches the existing single collision-aware native IK
and full-arm unknown-interior guarded action. Native/guard refusal cannot trigger
another intent. Existing observation-executor retry semantics remain unchanged:
it submits one planning attempt per action and handles only its pre-existing
explicit retry case. Native IK may choose another physical branch; the final
diagnostic preserves the modulo2pi joint difference from the predicted hint.

## Verification of the installed implementation

- Source and installed behavior: the same165 cases across nine affected files,
  zero failures/errors/skips. Scope includes source isolation, retained context,
  map identities/completeness, transformed portal math, unknown-only scores,
  floor-gain/upper-loss rejection, positive paired selection, nonconvergence,
  shared deadline, malformed IK and actual driver native/guard refusal behavior.
- Production build:15 packages, exit0, no source drift; receipt binds product
  commit4c09adb5 plus the pre-existing unrelated dirty source bytes.
- Install:291/291 checks, including new modules/imports and final driver bytes.
- One source selector invocation and one installed-equivalence invocation used
  the actual archived pre-view lease through the public capture consumer and a
  no-I/O transport. All11 archived reads matched, release occurred once. These
  are consumer replays, not fresh map acquisitions or sensor reintegration.
- The final installed call selected half-plus on823 current-unknown targets
  (stride9): baseline40 floor/652 volume, selected62/713. It took0.5523s, leaving
  9.4477s of the10s allowance. This is one timing sample, not latency reliability.
  Its target, hint, keys, masks and scores match the source invocation. The source
  invocation precedes final diagnostic-only metadata/frame checks; final installed
  tests and byte checks cover the committed implementation.
- The emitted hint equals the prior guarded endpoint. Exact named measured start,
  model, native executable/stable mapped dependencies, own mesh hashes,
  path constraints and all typed scene/guard fields match the prior qualified
  request. Its complete `CHECKED_GEOMETRIC_CONNECTION` response checks199 states.
  Raw scene bytes retain their own request hash; no reserialization/padding hash
  substitutes for identity. No new native call was needed. This is plan-only
  route reuse, not a fresh MoveGroup or physical-observation result.
- Skill validation passes. The demonstrated floor/volume tradeoff, independent
  sensor origins, portal and explicit snapshot/deadline ownership are recorded in
  `.agents/skills/elfin-regression-closure/SKILL.md`.

## Failed attempts and limits

All command scripts/arguments, outputs, exits and failures are retained. Two
initial collection attempts lacked an unrelated sibling fixture imported by the
ROS launch-testing plugin; pure geometry controls then ran with plugin autoload
disabled. The first actual geometry run exposed the transformed tangent above.
New boundary tests initially asserted list equality against ROS native arrays,
the driver's pre-wrapper attempt count instead of the actual executor value,
and an old kwargs shape after explicit context wiring. These fixture assertions
were corrected while preserving the original logs. Final endpoint audit initially
compared an entire JointState array with a canonical six-joint request; it now
uses named association before comparison. None of these failures consumed a
native request or a live/scored case.

Generation8 used no simulator, physical action, scored case, map write, new map
acquisition, native plan request or GetPositionIK service call. It used four
local refinements per runtime fixture invocation, once each for source and
installed. CPU geometry controls and synthetic policy matrices are separate
from those fixture invocations. Original generation1 acquisition-count and
other disclosed resource deviations are not waived or retroactively authorized.

Remaining product dependencies: independently classify the near-floor sensor
returns with real metrology/empty-scene and calibration controls; measure actual
post-view information gain; exercise prepare/local/connection, full cycle and
original3 in a separately frozen acceptance generation; only then explore varied
mixed sequences/capacity. Keep unknown, occupied, support, release and margins.
No capacity, physical impossibility or success-rate claim follows from this work.

## Machine evidence

- `portal_qualification.json`: exact per-sensor/per-key reclassification.
- `source_fixture.json`, `installed_fixture.json`: actual selector inputs,
  candidates, model/mesh/source identities, targets, gains/losses and timing.
- `guarded_endpoint_reuse.json`: exact route-identity audit and prior response.
- `summary.json`, `production_build01/manifest.json`, `install_check01.json`.
- `commands.jsonl`, `commands/*/result.json`, retained executable scripts and
  their version captures, followed by `manifest.sha256` for this generation.
