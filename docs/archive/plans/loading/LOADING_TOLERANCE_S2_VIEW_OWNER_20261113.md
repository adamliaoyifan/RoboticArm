# S2 pickup-view O preparation owner

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-OWNER
- owner: eng/codex/gpt-6
- base_revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- dependency: S2-VIEW-MOTION
- scope: plan-only O owner wiring; no controller, association, fusion or production budget default

## Contract and boundaries

Add one narrowly typed read-only pickup-view prepare service under the existing
joint_operation prepare owner. Keep the six-leg prepare/execute contract intact.
Only exact owner-retained SEARCH_INCOMPLETE probes may request views; a caller
cannot invent a gap or substitute a detection/placement. Retain the original
request, measured domain and non-renewing observation binding under explicit
resource/TTL limits. A new full prepare for a request invalidates old probes.
Failure to retain optional view context must not change ordinary planning.

A view request supplies current stamped six-joint start and explicit camera
search/range/IK/time limits. Select the exact retained raw acquisition, recheck
its identity and frozen observation, read latest content in the same O epoch,
re-admit the original target and full static scene, then call existing native
view motion preparation. Preserve every unknown/occupied source voxel and
configured collision margins. Recheck O content, full static scene, retained
acquisition and actual joint start after native certification before publication.
Retain an independently owned issued view receipt. It is not yet an execution
API. G requests explicitly report unsupported at this stage; ordinary G whole
preparation remains unchanged. No RGB pairing claim is added.

## Acceptance matrix

Environment: source Python against production installed Humble messages/native
workers, domain175, no Gazebo or hardware. Exact source/archive/dirty diff and
plan SHA frozen per numbered run. Foreign dirty paths remain untouched.

| Mechanism | Expected observation, minimum sample |
|---|---|
| Retention | exact immutable owner query roundtrip; expiry, replacement, byte/count eviction cannot renew or cross-bind; >=1 each |
| Normal plans/non-gap failures | no recovery context/camera RPC/path; >=1 success and IK/backend/budget-only refusal |
| Wrong query/domain/request or expired context | inactive view response before camera/path, >=1 each |
| Raw acquisition | correct exact identity reaches assessment; unavailable/wrong source returns no path, >=1 each |
| Latest O and original target | same epoch latest content requested; invalid target or changed epoch/unknown content returns no view, >=1 each |
| Full scene/start/source | preserve private O and pickup obstacle; missing ULD, attached tool, stale start, changed static world/map/observation after cert returns no view, >=1 each |
| Gap gating | finite-depth-only refusal/no useful view do not call IK; a localized raw gap reaches motion, >=1 each |
| Native motion | source adapter + actual native IK/connection/certifier issues a view; blocked start/goal emits no view, >=1 each |
| Wire/ownership | returned typed leg/digest/source equals independent retained owner receipt; capture/retention failure cannot issue success, >=1 each |
| Shared prepare lock/deadline | concurrent service refused; lock released after exception/deadline, >=1 each |

Exact procedures: local evidence runner s2_view_owner_gate.py runs focused
pytest test_pickup_view_owner.py, test_pickup_view_context.py and existing view
motion/proposal/acquisition suites; --native runs test_pickup_view_owner_native.py
with actual installed native workers; --suite preparation/endpoints reuses
existing native regression. Production build and check_install must pass with
all owned source bytes equal installed bytes. Each deterministic case once,
AND per mechanism, no production per-box reliability or latency estimate.
Every expected counterexample must produce its expected refusal. Zero triggered
samples means not_evaluated, never pass. This gate distinguishes nominal from
mutated inputs, and certifies conformance rather than a claimed success rate.

## Native counterexample isolation

Rehearsal native01/02 placed a12cm test obstacle at the start, but its volume also
covered the nearby goal and failed at IK. It did not exercise the connector's
start-collision refusal. Successor native03 uses a6mm constructed test obstacle,
checks the other endpoint's sphere-to-AABB clearance exceeds captured model FK
tolerance, and requires start: connection STATE_COLLISION; goal: IK NO_VALID_IK.
Record measured endpoint positions and obstacle/radius/tolerance before the gate.
These dimensions are declared test fixtures, never production safety margins.

## Evidence capture

| Boundary | T1 | Failure trigger | T2 payload | Window | Format/budget | Inspection |
|---|---|---|---|---|---|---|
| owner context/request | ids/reason/elapsed | any test failure/refusal | original request/domain/probe and service request/response | one case | CDR/JSON,64MiB/case | pytest case + hash inventory |
| source/scene/acquisition | source ids/reason | mismatch/absence | raw view, map fixture/private scene and before/after source records | one case | CDR/JSON,64MiB/case | replay archived exact source |
| native path | stages/native reasons | any refusal/timeout | all native request/response and knot trajectory, terminal workers | one case | CDR gzip/log,64MiB/case | native fixture replay |

Total512MiB/run, preserve all numbered attempts; never overwrite/teardown before
capture durable. Runner writes source archive, dirty patch, argv/env/config,
artifacts SHA inventory, exit/elapsed/drift and capture_complete/replay_possible.
Instrumentation overhead means timings are diagnostic only. Missing required
boundaries => incomplete evidence. No scored simulation seed consumed.

## Successor boundary

Actual controller dispatch, empty attachment recheck, persistent per-box motion
count/time, settling, independent new acquisition, conditional unique association
and actual-joint original-plan revalidation remain S2 work after this subtask.
The O three-box triggered-recovery/full-model and G stages remain mandatory.

## Existing O regression workload repair

Observer01 preserved failure: revision2->3 changed all2560 log-odds, zero cell
classifications/evidence sources and zero support fields. It correctly retained
PLAN_READY/ORIGINAL_SOURCE_CURRENT. The old test's revision-only proxy did not
trigger its claimed recertification case. Test-only repair now records two
separate workloads: identical rays require unchanged planning content/no second
certification; a declared far-corner hit endpoint, <=4 standard integrations,
requires an actually observed classification change. For the latter require two
accepted actual native certifications at original/latest revisions and final
six-leg issuance at the latest one. No production perception/planning changes.
Missing classification sample in the bounded fixture is a fixture failure,
not an acceptable recertification pass. Original raw requests/responses, derived
analysis and teardown remain in observer01; record all successor inputs too.
