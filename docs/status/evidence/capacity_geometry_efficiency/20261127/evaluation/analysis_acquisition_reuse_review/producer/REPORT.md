# Pickup acquisition reuse: frozen producer review

Authority: `/tmp/elfin-capacity-geometry-20261127` at
`6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`. Producer source review and eight
pure in-memory controls only; no ROS imports, native planning, simulation,
seed replay, future sequence, product edit or commit. The parent supplies the
observation of 290 field-identical seed1 responses; this unit did not remeasure it.

## Decision supported by producer evidence

For a **single complete FrozenObservationBinding**, an available camera view
retains its original immutable bytes until it becomes unavailable. It is never
legally replaced by different camera bytes under that binding, and an absent
camera is never restored by duplicate retention. This makes reuse of a previously
validated immutable view compatible with the producer contract **provided each
current-retention check also reports that exact binding's camera available**.
The existing retention response has that field; checking only quality/binding
validity is insufficient. Planning-side Entry/accounting/current checks remain
owned by the parent and were not reviewed here.

Source paths below are relative to the frozen root; `source_evidence.json` binds
exact SHA-256 and line-numbered excerpts for every claim.

## Content, binding and availability

- `src/luggage_perception/luggage_perception/pickup_view_evidence.py:20–34,49–68,81–93`:
  frozen dataclass; depth and region become owned `bytes`, camera transform and
  intrinsics become tuples. Capture preserves original invalid depth values.
  `:106–110` binds acquisition stamp/instance/generation to the domain;
  `:130–137` hashes metadata, exact depth/region and association RGB bytes.
- `pickup_view_association.py:16–45,86–109`: association RGB and candidate metadata
  are immutable owned values. No latest image is substituted during reads.
- `directed_suction_quality.py:98–121`: support/domain binding, effective model
  and sampling arrays are copied; arrays use immutable byte buffers. Camera
  evidence has an independent digest; quality `samples_sha256` does not include it.
- `pickup_view_service.py:108–139`: exact requested acquisition and matching
  detection are required. A bound request uses frozen lookup exclusively. It
  serializes the stored view, then checks availability and digest again to catch
  revoke/expiry/change during a multi-megabyte copy. Invalid reads return no view.
- `frozen_suction_observation.py:115–148`: duplicate retention validates the
  quality domain/policy/sample identity and returns the old binding immediately.
  It does not replace or fill in camera bytes. A repeated different view with
  identical quality samples leaves the original frozen view intact.
- `frozen_suction_observation.py:155–177`: a new entry initially captures the
  current immutable view. Existing entries can only lose their camera due to
  resource pressure; their quality context, original binding and expiry remain.
  `:190–199` returns a projection of that current optional-camera state.

Consequently, repeated **successful** reads under the same complete frozen
binding and matching request identity must expose the same field content. The
legitimate response transition is success to refusal/unavailability; the source
has no same-binding camera update path. Transport CDR byte equality is a separate
question from message-field equality and is not evaluated here.

For an **unbound rolling acquisition**, the contract is deliberately different:
`suction_acquisition_history.py:124–162` refuses a same-acquisition camera digest
conflict by dropping camera evidence while retaining matching quality samples.
It does not serve the replacement camera. A quality/domain/sample conflict clears
history and raises. Different stamp/domain captures are different acquisitions.

## Invalidation matrix

| Event | Rolling acquisition history | Already frozen binding |
| --- | --- | --- |
| New capture, same object identity | Adds a distinct immutable acquisition; old entries remain until TTL/resource eviction (`history:139–169`). | Does not mutate prior frozen entries (`frozen:84–89`). |
| New rolling camera bytes consume camera budget | May strip old history camera while keeping quality (`history:109–121`). | Independent frozen camera remains; no propagation callback exists. |
| Same-acquisition camera contradiction in rolling history | Drops history camera and records both digests (`history:153–161`). | Already frozen immutable camera remains; its task-owned retention is independent. |
| New frozen quality entry needs bytes | Not the same store. | Can strip old camera only (`frozen:155–163`), or evict a whole row for record/quality-byte limits (`:164–165`). |
| Original TTL expires | Exact history lookup expires/removes row (`history:94–97,178–182`). | Both quality and camera lookup refuse (`frozen:181–199`). Reads/duplicates do not extend TTL. |
| Box ID or generation changes | Detector clears directed service/history. | Detector explicitly invokes `revoke_all()` (`scripts/luggage_detector_node.py:1361–1369`). |
| Effective contact model changes | Exact policy checks apply on retention. | Frozen service camera lookup rejects policy mismatch (`frozen_suction_service.py:100–104`); existing store bytes alone do not prove validity. |
| `revoke(request, observation)` / `revoke_all()` | Separate history store is not implicitly touched. | Removes entry / removes all and increments epoch (`frozen:201–212`). Re-retain creates a new retention_id. |
| Robot/camera motion or suction event | A new acquisition can have new geometry. | No direct motion revocation in these producer ports. Vacuum callback resets body-geometry accumulation, not frozen retention (`detector:1353–1359`). Physical stationarity/movement remains an execution/planning premise. |
| Planning Entry `forget` | No producer `forget` operation found. | No automatic producer callback found; parent owns local invalidation. This review does not assert forgetting an Entry revokes perception storage. |

The strongest missed-invalidity case for a quality-only current check is camera
resource eviction. The original quality object and complete binding remain
valid while `pickup_view_available` becomes false. Short-lived history conflict
is **not** an extra invalidation of an already-frozen view under the implemented
producer contract; treating it as such would require a new cross-store policy.

## Existing retention metadata and race boundary

`frozen_suction_service.py:43–89` validates the expected complete binding, requested
acquisition/detection and effective contact policy. After any initial quality copy
it checks store existence and policy again (`:78–81`), obtains the camera projection
through a policy-checked lookup (`:82–84,100–104`), and returns
`pickup_view_available`, `pickup_view_reason` and `retained_observation_bytes`
(`:85–88`). Thus the existing response can distinguish the camera-only eviction
case without an IDL extension or another image transfer.

That boolean represents the observed state at the camera lookup. It is not a
lease protecting the camera from eviction/revocation during subsequent work.
The optional `on_retained` callback runs after result fields are filled
(`:92–97`) without another validity check; Get's `on_read` also follows its final
recheck (`pickup_view_service.py:140–147`). Neither service guarantees availability
for all time after the returned response. The immutable object itself is safe
from mutation, but availability must still be checked at the existing use and
post-work boundaries. Reusing one historical `true` for an entire Entry would
remove this check; forwarding the freshly returned availability into every
existing current check can preserve it. Whether all planning-side paths do so is
outside this producer unit.

## Controls and limits

`controls.py` imports frozen ROS-free classes and existing synthetic measured-plane
fixture data. Eight deterministic assertions passed: immutable capture/samples;
same binding refuses replacement camera bytes; rolling camera conflict does not
mutate frozen camera; duplicate retain does not renew TTL; camera-only eviction
preserves exact quality object; same-binding camera cannot be restored; revoke
and recreation change the token; revoke-all removes the binding. No `rclpy` module
was imported. Quality size was 593497 bytes and camera size 1504 bytes in this
synthetic case. These values are fixture sizes, not seed1 memory measurements.

The eight cases are an AND of source-behavior controls, one run each; they do not
estimate live reliability. Service callback race behavior is source-established,
not stress-tested here. Parent acceptance should include fresh camera-availability
false, expiry, revoke, effective-policy change, local moved/forget and an invalidation
between pre/post checks. No performance improvement or completed-case improvement
is claimed.

Reproduce from primary workspace:

```bash
python3 -B docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_acquisition_reuse_review/producer/controls.py
```
