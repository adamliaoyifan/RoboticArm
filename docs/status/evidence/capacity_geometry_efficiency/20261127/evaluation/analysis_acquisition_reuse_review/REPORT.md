# Immutable pickup acquisition reuse: ownership review

**A narrow acquisition cache is feasible without changing the IDL, but today's
`PickupViewPrepareOwner._current()` is insufficient by itself.** Its quality
retention check discards the existing optional-camera availability fields. The
perception owner can evict camera bytes while preserving the quality context,
binding and original expiry. A cache that ignores this event changes a current
refusal into reuse of unavailable evidence.

The smallest defensible design retains the successfully decoded immutable
`PickupViewEvidence` in the exact planning context Entry and substitutes a light
expected-binding Retain check **at each cached acquire boundary** for the original
image-bearing Get. Require freshly returned `pickup_view_available`, the same
complete binding and current policy. Keep all existing retention/current checks.
Using only the earlier `_current` receipt loses the separate acquire check: a
camera eviction between that retain and the old Get would newly succeed. Neither
receipt is a lease. This is a design review, not an implemented or
performance-qualified optimization.

Authority is frozen `/tmp/elfin-capacity-geometry-20261127` at
`6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`. Only this new evidence directory was
written. No product, contract or previous result was modified; the root's later
instruction authorizes an evidence-only commit. No
ROS/native/simulator call or future sequence was read.

## Observed motivation, separately bounded

The closed seed1 terminal summaries report 290 acquisition RPCs whose 68 distinct
CDR byte forms decode to equal complete Response fields. Their evidence digest is
`58fd3b483fa3ad46ce22351aa7b25701fa684e2a6af665a930b2212d7c654161`;
depth, mask and RGB bytes each have one identity. The byte-level difference cause
is not established. Their RPC host interval union is 30.298552806 s, nested within
recovery preparation/action time, not an additional stage to add to that time.
There were 306 recovery attempts for 20 physical contact hypotheses, 290
`NO_LOCALIZED_MISSING_MEASUREMENT` refusals and then 16 unavailable-context
refusals, with zero dispatched motion.

This review binds the two existing small summary hashes and extracts those fields
to `workload_summary.json`; it did not decode another 290 payloads or remeasure
the run. These observations motivate removing repeated immutable-image transport.
The 30.298552806 s is only an optimistic upper bound on removable retrieval-RPC
interval time, before replacement light checks and local work; it is not a
predicted saving. These observations do not measure cache latency, memory behavior, saved total elapsed time or
an improved recovery outcome. Faster attempts can change how many hypotheses
fit before the same context expiry; no attempt/budget renewal is implied.

## Source-established ownership and invalidation

| Boundary | Exact source behavior |
| --- | --- |
| `view_owner.py:133–141` | `_acquisition` constructs an explicit domain/detection/generation/full frozen-binding request. `view_from_message` validates layout, acquisition binding and complete evidence digest. |
| `pickup_view_evidence.py:20–110,114–137` | Frozen acquisition/evidence records own immutable image bytes and tuple metadata; digest includes images and association RGB. New frames/CameraInfo/TF do not update a retained acquisition. |
| `frozen_suction_observation.py:139–177` | An existing binding never replaces or reacquires its camera view. An existing view can be stripped under mandatory quality-memory pressure, leaving quality and binding unchanged. |
| `frozen_suction_service.py:43–104` | Expected-binding checks validate exact acquisition and current contact policy; response already includes camera availability, reason and retained bytes. These are independent of successful quality retention. |
| `actual_contact.py:31–35,82–114` | `ContactRetention` currently exposes only retained/reason/observation, dropping all three camera fields from that response. |
| `view_owner.py:143–161` | `_current` checks live requested start, joint age, complete retained observation binding and exact local context identity. It does not check camera availability. |
| `view_owner.py:90–113` | Independent execution-owner `check()` has its own retention path, acquisition comparison and final context/issued-receipt identity checks. It must receive the same new availability guard. |
| `view_owner.py:212–217,239–240` | Motion/source callbacks and final issuance recheck live scene, start, retained observation and acquisition, plus current map. Reuse must preserve all these calls. |
| `view_context.py:75–151` | Entry has a fixed `expires_at`; duplicate remember, lookup and issue do not renew it. Forget/count/byte eviction remove the Entry. Issue compares the original context by object identity. |
| `prepare_node.py:301–344,459` | Start-state/domain checks remain active; ordinary reprepare forgets its previous local recovery context. |
| `view_reprepare.py:92–106` | Post-motion continuation deliberately fetches a **new unbound acquisition** and associates it to the previous view. It must not use the old Entry's cache. |

The independent producer review in `producer/REPORT.md` establishes the crucial
invariant: within one complete frozen binding, optional camera state is either
the original immutable view or unavailable. There is no legal replacement with
different bytes under that token. A rolling-history camera conflict does not
modify an already frozen view; different stores own their original resources.
Changing generation/identity revokes frozen entries; policy mismatch, expiry,
explicit revoke and whole-row eviction refuse. `forget()` is local planning
invalidation and must remove its cached reference without recreating the Entry.

Robot movement is not an automatic producer camera invalidation. Planning still
checks actual joints against each requested start and their maximum age; execution
still checks full current scene/map and motion conditions. Physical pickup
stationarity remains the existing premise: caching cannot detect an unreported
box movement that the original ports also cannot detect. Acquisition-time camera
pose stays historical even if the robot/camera later moves.

## Minimal interface and storage proposal

1. Extend the internal immutable `ContactRetention` result with the already-wired
   `pickup_view_available`, `pickup_view_reason` and `retained_observation_bytes`.
   Populate them from the validated response in `FrozenActualContactPort.retain`.
   Missing/unknown availability must fail closed for the **view** consumer;
   ordinary suction-quality retention must retain its existing semantics.
2. Add a small
   view-only guard requiring `retained`, complete matching context binding and
   camera availability. Use it after every existing retain in initial prepare,
   `current(candidate)`, final current and independent `check()`. A historical
   receipt is not stored as authority for later uses, and does not replace the
   separate acquire-boundary check below.
3. Add optional immutable acquisition state to `_Entry`, with narrow methods
   such as `cached_acquisition(context)` and
   `remember_acquisition(context, validated_view)`. Both hold the existing lock,
   call `_expire`, require `row.context is context`, and never recreate a missing
   row. Validate exact domain/box/acquisition stamp/instance/generation before
   attachment; only a successful `view_from_message` result can enter the cache.
   Retain the original fixed `expires_at`; keep insertion/eviction order unchanged.
4. Keep `_acquisition(context, deadline)` as the common boundary for all three
   call sites. On a cache hit, read the immutable object from the live local Entry,
   then perform a fresh lightweight expected-binding Retain at this acquire
   boundary and enforce camera availability; finally recheck local Entry identity
   before returning. Do not authorize the hit using an earlier `_current` receipt.
   On a miss, perform the current Get RPC/decode with its existing source recheck.
   After the RPC, attach only if that exact context
   still exists; forgotten/replaced/expired Entries cannot be resurrected. A miss
   failure is not cached, and no different acquisition is substituted.
5. Include `view.size_bytes` in Entry resource accounting and in every issue/replace
   path. If `issued.view` is the same immutable object, either count it once by
   explicit identity or conservatively twice; never omit its bytes. Prefer
   best-effort optional cache admission: if the new cache reference cannot fit
   the existing total `max_bytes`, keep current uncached behavior instead of
   evicting mandatory contexts merely to accelerate a read. No new TTL, byte
   allowance or detached global cache is needed. Cached image ownership should
   not extend beyond the original Entry/issued-receipt lifetime.
6. Record cache hit/miss, context/binding/evidence digest and original captured
   response identity. A hit is not a new acquisition/RPC, must not update the
   acquisition stamp or emit fabricated RPC duration. Keep the first original
   camera payload available as evidence. Producer `on_read` diagnostic pinning
   is already keyed to the acquisition; skipping later reads changes retry
   opportunities after a diagnostic I/O failure and must be reported, not hidden.

There is no need to cache a complete recovery Action, assessment or motion plan.
Different query IDs/contact footprints still run `assess_pickup_observation`;
view proposals still depend on their exact need and explicit sampling inputs.
Current joints, map/target admission, static scene, IK, certification and original
recovery budget remain independently checked. No contact-position-only cache is
proposed, and `NO_LOCALIZED_MISSING_MEASUREMENT` is not made a permanent verdict.

## Concurrency and failure boundary

Availability in a fresh Retain response is a point-in-time check, not a lease.
The service checks the camera near response construction; optional diagnostic
callbacks run afterward. Get also has a final source check followed by optional
diagnostics, so neither promises indefinite availability after returning. Keep
the existing post-work and execution-side checks rather than expanding the
meaning of the boolean. A cache avoids the large payload copy whose current Get
performs before its second source check; it does not authorize skipping checks
at later motion/publication boundaries.

In the explicit adversarial sequence `initial retain -> camera stripped -> acquire`,
the original Get refuses. A naive cached return succeeds; the proposed fresh
Retain at acquire sees false and refuses. If stripping occurs after the final
acquire validation, neither the old Get nor a replacement light query can promise
an indefinitely current response. Subsequent work/publication/execution checks
remain mandatory. Thus immutable content reuse can preserve the authority and
invalidation contract at the acquisition boundary, but removing that boundary's
source check is **not equivalent**. Exact event-timing equality with a slow Get
is neither claimed nor a cache performance contract.

The shared preparation lock serializes owner prepare/check, but the store should
still use context identity under its own lock for get/admit/issue. Tests must
force expiry/forget/replacement between RPC return and cache admission, and
between cache hit and final publication. Cached data may remain locally immutable
while its use is forbidden; false availability must refuse even when bytes exist.
The detailed refusal reason may preserve the existing acquisition-unavailable
prefix with the producer camera reason; it must never become a new success.

## Required controls and demonstrated scope

Eight producer-only in-memory controls passed: immutable buffers, same-binding
view nonreplacement, rolling/frozen independence, no TTL renewal, camera-only
eviction preserving quality, no camera reacquisition, revoke/recreate token change,
and revoke-all. They exercise existing source behavior, not an implemented cache.

Before accepting the proposed consumer, require behavior controls for:

- first validated miss then a hit with fewer payload RPCs, unchanged existing
  current-retention checks, an independently identified lightweight check at each
  cached acquire, and unchanged per-query assessments;
- valid quality + camera unavailable after a hit; reject despite cached bytes;
- camera stripped after initial retain but before acquire: naive old-receipt hit
  must demonstrate the false-success control, and the fresh acquire check must
  refuse; stripping after acquire must be caught at the next required check;
- unchanged binding with policy mismatch, original producer expiry, revoke and
  context expiry; none may use old success or create a new retention token;
- stale/moved start, latest map/scene changes, and source changes during native
  certification; preserve failure and suppress issued plans;
- wrong wire digest/domain/generation, unavailable RPC and timeout on misses;
  no poisoned or negative cache entry;
- forget/rebind races and cross-task/cross-domain same-contact lookups; preserve
  exact owner identity with no fallback;
- max byte/count limits, optional cache-too-large fallback, issued-view sharing,
  expiry/forget release, and no read/issue renewal of original TTL;
- independent `check()` rejecting camera-only eviction after plan issuance;
- fresh post-view continuation fetching the new acquisition, plus cancel/deadline
  behavior, truthful hit diagnostics and no invented RPC accounting.

Existing homes are `test_pickup_view_context.py`, `test_pickup_view_owner.py`,
`test_pickup_view_reprepare_owner.py`, frozen-contact transport tests and
`test_frozen_pickup_view.py`. Required consumer-cache controls and performance
measurement are **not_evaluated**. The closed seed1 workload is not reissued.
