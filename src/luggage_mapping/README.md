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
`planning_current` obtains fresh complete evidence and compares exact native
classification, active coverage and measured support heights, while requiring
the same epoch/configuration/validity generation and nondecreasing acquisition
versions. O log-odds-only revisions can therefore preserve a planning verdict;
known/unknown/occupied or support changes cannot. It never refreshes the retained
observation timestamp. Complete-operation prepare and execution share this
content comparison; changed content still requires full native recertification.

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
Independent planning request bindings use source identity; O/G planning-current
checks and runtime collision-map reuse compare native content after their own
source admission. There is no automatic fallback between these comparisons.

Receipt windows admit an integrated frame with `map_revision=0`: an observed
frame need not change occupancy. Identifiable malformed receipts poison their
own epoch/window and cannot be healed by a conflicting replay. Unidentifiable
malformation remains fail-closed until the reader admits a strictly newer owner
epoch. A receipt callback cannot reset owner identity on its own.
