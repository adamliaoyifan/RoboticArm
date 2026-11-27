# O1 negative-observation qualification review

## Decision

**Do not automatically shrink the retained cargo model in this campaign.**
The original two-snapshot delta proposal has a reproduced temporal
counterexample. The new receipt-window consumer closes that temporal gap but
does not provide the missing spatial/error qualification. Keep the existing
10% size growth,5-degree yaw bound and5mm away-contact allowance unchanged.
O1 automatic geometry replacement remains `not_evaluated`; root runtime may
record baseline/final temporal evidence without modifying the static object.

Implemented prerequisite: `d5cb4c267fcf224d907131ec73b68e0b03271241`.
111 focused/map-reader tests pass; no Gazebo, native RPC or scored run occurred.

## Direct observation: the old temporal predicate fails

`delayed_sensor.cpp` links the unchanged frozen G7 `libuld_occ_observer_core.so`.
It builds a small synthetic map and integrates three acquisitions, with one
same-sensor rejection control:

| Boundary | Sensor acquisition | Owner outcome |
|---|---|---|
| Baseline | camera1000 | INTEGRATED; global stamp1000; selected cell unknown |
| Late arrival after baseline | LiDAR950 | INTEGRATED; selected cell becomes sensor-free |
| Final | camera1100 | INTEGRATED; global stamp1100 |
| Same-camera old control | camera950 | OUT_OF_ORDER |

With settled cutoff1000, the selected cell is not newly observed after settling,
even though both snapshots satisfy the proposed global timestamp gate and the
cell changes from unknown to sensor-free. `delayed_sensor.json` records this
core-only reproduction. It is not a claim that this exact schedule occurred in
an archived physical run.

Source-established mechanisms:

- `src/uld_occ_observer/src/observer.cpp`: out-of-order rejection is per sensor;
  each integrated acquisition increments observed_revision and the exported
  last_integrated_stamp_ns takes the maximum across sensors.
- `src/uld_occ_observer/src/observation_ingress.cpp`,
  `src/uld_occ_observer/src/observation_worker.cpp`: finite queues retain original
  acquisitions; dequeue/publication time does not change their acquisition stamp.
- `src/luggage_mapping/luggage_mapping/snapshot.py::MapVolume` and
  `src/uld_occ_observer/include/uld_occ_observer/snapshot.hpp::CellValue` expose no
  per-cell acquisition time.

## Implemented temporal proof

`ObserverSnapshotPort.qualified_free_transitions(baseline_snapshot,
final_snapshot, settled_stamp_ns)` returns immutable `FreshFreeTransitions`:
`qualified`, `reason`, x-fastest `cleared_indices`, complete integrated receipt
identities and `window_sha256`; `.record()` is JSON-friendly.

The existing topic is `<observer_prefix>/receipts`, default
`/uld_occ_observer/receipts`, message `uld_occ_observer/msg/UpdateReceipt`,
RELIABLE/KEEP_LAST1024/VOLATILE. The new consumer retains at most4096 integrated
revisions. Every revision in `(baseline.observed_revision,
final.observed_revision]` must be present exactly and every original acquisition
stamp must be strictly greater than the settled cutoff. Arrival order and exact
duplicate publication are harmless; gaps, conflicts, eviction, malformed
receipts or any delayed old frame refuse the whole proof. Ordinary map capture
does not depend on this additional proof.

Both snapshots must preserve source epoch/config/geometry/clock, validity
generation, scene, initialization, verified-empty digest, grid and active mask.
Only prior non-sensor-free cells becoming `(state=1, evidence_source=1)` qualify.
Unchanged old sensor-free cells remain excluded even when fresh frames were
integrated elsewhere. The full interval must include those unrelated frames
too, preventing a high global stamp from hiding an old fusion transaction.
G is deliberately outside this interface's qualified scope.

Overlay audit did **not** find a stale-sensor restoration loophole in unchanged
O: `verified_empty.cpp::compose_verified_empty` never overlays an existing sensor
value, `structural_occupancy.cpp::compose_structure` always preserves immutable
structure, and reset/restore/initialization rotate epoch. This finding does not
generalize to G's geometry removal path. Structural-source removal under the
same configuration explicitly refuses. Existing declaration or verified-free
cells alone never constitute a sensor-free transition.

## Why temporal qualification is insufficient for model replacement

At the discrete set level, retaining a conservative AABB around `B minus F` is
valid **if F is already qualified as a conservative empty set**. The old OBB B
must also remain a valid bound for the settled owned object. This is a conditional
geometric statement; a new timestamp does not establish either premise.

The current owner uses OctoMap probHit0.7, probMiss0.4, occupancy threshold0.5;
an admitted ray through a voxel supplies a miss, and the whole voxel exports
FREE once fusion crosses its threshold (`occupancy_grid.cpp`). The output does
not supply a bound for range noise, extrinsics, acquisition motion, within-cell
coverage or thin/occluded objects. This review does not invalidate existing map
planning policy; it identifies the extra inference required to discard a
separate conservative geometric model.

`attachment_geometry.yaml` explicitly labels its10%/5-degree/5mm allowances as
diagnostic bounds without a statistical coverage claim. Current placement
admission requires the complete attachment envelope **and** known-free map
volume. Neither that conjunction nor a similarly named collision_margin_m
establishes that O negative evidence can replace those independent uncertainty
allowances. Expanding a cropped result by collision/vertical margin has no
demonstrated coverage relationship to the eliminated size/yaw/contact errors.
Keeping the original margin inside B before clipping is not evidence that the
same allowance remains after part of B has been removed.

## Minimum evidence needed before enabling replacement

1. Define the specific negative-observation authority and its container-frame
   spatial error bound. Identify sensor/range/incidence/coverage/TF assumptions,
   voxel support and unsupported cases. Qualify this from retained calibration
   or measured evidence; absent bounds remain unavailable, not zero or a borrowed
   planning margin. A valid temporal window is necessary but insufficient.
2. Define how those bounded errors erode observed free space to an admissible
   F_safe. State which prior size/yaw/contact uncertainty components that evidence
   can constrain and which remain propagated exactly once. Keep independent
   safety allowances until replacement authority is demonstrated.
3. Require a settled, stationary, correctly associated own object whose current
   pose/model identity matches the baseline. Keep current scene/ACM, unrelated
   objects, all OCC, retained snapshots and unknown/unobserved regions immutable.
4. Verify the proposed geometry operator offline on aligned and arbitrary-yaw
   boxes: every part of the old OBB outside F_safe must remain inside the result.
   Use full cell/OBB intersections, not centers; preserve inactive/out-of-domain
   portions and face/edge/corner boundary ambiguity. If any such portion prevents
   shrinkage, return unchanged. A union AABB may refill carved cavities, which is
   conservative and must not be reported as useful shrinkage.
5. For an eventual update, replace only the exact owned ID after current-scene
   comparison; preserve ACM verbatim and verify next-prepare scene identity.
   Positive spatial qualification and stale/identity/ambiguity/missing-bound
   negative controls must precede a live claim. No live run was needed to prove
   the current gap or test the temporal prerequisite.

## Verification and retained limitations

`pytest01.log`:71 focused tests passed. `pytest02.log`:108 passed, three
cross-package fixture imports failed because the planning test directory was
missing from PYTHONPATH. `pytest03.log`:the exact expanded111-test selection
passes with that explicit fixture path; no product change was made to hide the
harness error. The native-core reproduction and test source are retained.

The consumer has not been separately qualified as a complete ROS live pipeline;
root owns runtime capture integration and the behavior check that a valid
temporal window leaves the retained static model unchanged. No capacity or
success-rate improvement is claimed by this prerequisite.
