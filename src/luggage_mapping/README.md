# Shared read-only map boundary

`luggage_mapping` depends on map/geometry/message contracts, not packing or
planning. `surface` and `source` hold immutable snapshots/provenance, `admission`
owns common validity/epoch gates, and `observer` reads one exact O lease for both
surface and volume. Packing and complete-operation preparation use that reader.
Old planning import paths are compatibility exports of the same class objects.

`configuration.owner_configuration` resolves one deployment grid and writes
content-addressed immutable O geometry/config files. The integrated hardware
placement launch selects `occupancy_backend=observer` (default) or `grid_g`,
starting exactly the selected producer. Source files are not modified.

O's default service-input mode awaits an actual integration client; it does not
assert a free/ready ULD on launch. Subscription mode requires an explicit raw
optical point-cloud topic/frame. Segmented cargo points cannot substitute for
sensor rays. Sensor ingestion and the complete default operation client are
separate convergence units. G uses its native single-snapshot query path with
volume evidence enabled; G full transport and O regional access still differ.

`ObserverSnapshotPort.current` retains strict source-version semantics.
`planning_current` is a metadata-only `lifecycle_and_world` gate for the two
prepare and two pickup-view currentness callbacks. O acquires/releases a lease;
G acquires/releases a qualified summary token. Neither reads cell/surface pages.
Both require the same producer, scene, hull, epoch, configuration, clock,
validity generation, initialization and verified-empty authority; revisions and
acquisition stamps cannot go backwards. Prepare/view require fresh acquisition
age even when capture uses static persistence. Each caller also checks its
static PlanningScene and frozen observation/start. Sensor content changes do
not revoke the retained certificate. Complete preparation certification and
placement admission remain mandatory; before every execution leg (including
leg zero), fresh complete geometry is checked by native route/support admission.
The lightweight gate never grants motion permission on its own.

## Source identity versus native collision content

Two comparisons answer different questions. Use their explicit names at call
sites; neither comparison updates evidence or authorizes execution.

| Function | Inputs and comparison | Exclusions / caller obligations |
|---|---|---|
| `source.same_planning_source_identity` | Two `OperationMapSource` values; compare planning provenance, including `map_revision`, content digest, epoch/configuration and validity/initialization identity | Ignores `observed_revision` and `last_integrated_stamp_ns`; caller still checks freshness. Wrong input types return false. |
| `snapshot.same_native_collision_content` | Two complete `MapSnapshot` values; compare native volume geometry/states/active coverage and surface bounds/grid/states/top heights | Ignores provenance, revisions and timestamps; caller separately admits backend, epoch, configuration, validity generation, acquisition progression and age. |

For example, a log-odds-only update may advance `map_revision` without changing
the native collision data. The source-identity comparison then returns false,
while the native-content comparison may return true. The map port still applies
source/freshness admission; changed native content requires full recertification.
Independent planning request bindings use source identity; explicit offline
comparisons and runtime collision-map reuse can compare native content after
their own source admission. O/G planning-current gates compare lifecycle only. There is no automatic fallback between these comparisons.

Receipt windows admit an integrated frame with `map_revision=0`: an observed
frame need not change occupancy. Identifiable malformed receipts poison their
own epoch/window and cannot be healed by a conflicting replay. Unidentifiable
malformation remains fail-closed until the reader admits a strictly newer owner
epoch. A receipt callback cannot reset owner identity on its own.

O configuration identity accepts the optional `occupancy_free_threshold`.
An explicit disabled value equal to `occupancy_threshold` is removed as one
standalone YAML scalar line before hashing, preserving the legacy byte identity;
an enabled lower value remains bound by the digest. Native and Python loaders
are cross-checked by the hysteresis configuration tests. Occupancy state in a
snapshot is authoritative; a consumer must not infer it again from log odds.

## Read-only placement planes

Build `luggage_surface_geometry` and `luggage_mapping` together. The observer
reader keeps the existing `capture()` API. To request labels, use

```python
snapshot, layer = port.capture_placement_surface(
    scene_revision=scene, request_id=request, expected_epoch=epoch,
    expected_revision=revision, deadline=deadline)
```

The new path reuses the exact record assembled and checked against native
volume pages before serialization. The lease is released in the existing
reader. A bad page fails the whole capture. For an existing admitted capture
use `luggage_mapping.placement_surface.derive_placement_surface(snapshot,
expected_source=pinned_source)`. That path also decodes the saved confirmation.
Neither API renews the evidence. Always check lifecycle with the owner before
reusing results. No derived data is written to the map or published by default.

Layer fields follow [y,x], with XY cell corners at `origin_xy_m` and absolute
container Z in metres. Free columns retain floor Z, unknown columns have NaN.
Confidence retains the native sensor, initial or geometry evidence. Only
measured occupied tops can carry plane labels. An incomplete ceiling bin
retains its measured top but stays unlabeled. Contours contain [x,y] cell
centres. Use the mask to preserve holes. Plane equations are n·p + d = 0
in container_link. Residuals are observed minus fitted vertical height in mm.

Inspect height_counts_m, residual_p95_mm and peak_to_valley_mm for uneven
surfaces. Counts describe the patch, not a candidate footprint. A tilted or
rough plane does not add contact at a lower height or clear unknown volume.
