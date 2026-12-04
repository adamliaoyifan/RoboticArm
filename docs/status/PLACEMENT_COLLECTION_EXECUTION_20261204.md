# Placement evidence collection: execution generation 20261204

- status: in_progress
- approved_plan: `6edf95e4` / `dfac5fb3`
- historical_product: `3460810f`
- evidence: primary workspace `docs/status/evidence/placement_decision_collection/complete_20261204/`

The collection does not change geometry, placement ranking, improvement windows,
work allowances, unknown semantics or certification. Historical evidence remains
unchanged. New live observations cannot fill missing historical input fields.

## Restored historical evidence

`placement_collection_archive.py` verifies original CDR hashes and request/response
identities, decodes native diagnostics, joins work dependencies and freezes the
finite connection sample. 806 calls and 84 certification responses were restored.
All 806 have ordered state rejection counters; the counters conserve checked states.
The 33 selected unique requests have the original 5 s allowance, 0.01 rad checking
step and 50,000 state limit. Eight configurations give 264 matrix cells.
Dependency membership is not proof that an edge survives in the final curve.

`placement_collection_maps.py` recovers 14 full captured maps through the production
assembler. It checks complete pagination, identity and top-accepted content hashes.
Each box has the last complete pre-release capture and the accepted-top map; the
first four have a following prepare map. The fifth has no next box. Pre-release
capture is 2.95–3.54 s before release, not the instantaneous release state.

The legacy complete-preparation exporter was actually run. It rejects the historical
run with `MISSING_EXACT_MEASURED_SUCTION_CAPTURE`; the original live run did not enable
that collector. Recovered admission maps alone do not qualify D1–D5 as full fixtures.
The 96 frozen references remain geometrically rejected and are not sent to motion.

## Diagnostic implementation

- Opt-in `ELFIN_PLACEMENT_COLLECTION`: bounded per-request decision events, full
  work keys/dependencies, budget state, certificate decisions and frontier deltas.
  Capture health records bytes, sequence, emit time, writer CPU and process peak RSS.
  A capture failure never authorizes a plan or silently changes the search.
- Opt-in observer watched-cell capture: startup-only, geometry/resolution-bound
  finite ROI (maximum 4096 active cells), actual committed hit/miss probability
  changes, source observation and selected raw endpoints/TF. It never writes a map.
  No claims about saturated unchanged rays or points removed before fusion.
- The existing full-preparation importer now preserves recorded canonical cargo
  authorities and underlying sensor-free provenance rather than deriving a replacement.

## Verification and matrix boundary

Installed tests compare diagnostic on/off dispatch inputs and results, including
deferred work, cancellation and write failure. Native observer checks compare all
125,000 fixture cells with an uninstrumented store, validate first-hit evidence,
resource-limit reporting and late ROI reconfiguration refusal. Test wiring failures
are retained in `controls01`–`controls03`; they are not scored product attempts.

The connection matrix uses one new native process per cell and the existing
independent validator. Seed indices 0/1 map to the existing runner's OMPL seeds 1/2.
The complete expanded order and CPU topology must be frozen before invocation.
Timing includes failed calls; startup and independent validation are separate.
No P95, physical execution, reliability or capacity inference follows from this matrix.

## Completed native matrix and final capture wiring

`native_matrix01` completed all 264 cold-process cells in 1628.0 s including
startup and independent validation. Native validated counts (66 cells/config)
are EIT* off/on 38/38, RRTConnect off/on 20/22. Direct checking succeeds on 8/66
cells in each backend's enabled configuration. These are finite stratified edge
results, not whole-operation success or a policy recommendation.

A second diagnostic-only commit preserves the original RPC producer separately
from cache consumers, expands actual graph QoS/types/rates during rehearsal, and
shares a bounded recorder callback between release and failure events. Five event
snapshots plus prehistory and final give a maximum of seven. A missing snapshot
ACK is never retried; closed sensor bytes determine coverage. No motion or map
command is introduced. Live evidence remains pending until actual capture audit.

Additional installed controls: 102 passed (`controls07`), four exact-score/interval
controls, one independent voxel-margin control, and six release/provenance tool
controls. Earlier harness collection/input-identity failures are retained; they
are not product attempts. Full historical preparation export still fails missing
exact measured suction capture, and the 16 D/G cells remain explicitly unexecuted.

The first non-scored rehearsal stopped before product work: the 17-topic frozen
list includes two `grid_g` topics with zero publishers under `observer`. Source
routing confirms the driver instead consumes `/uld_occ_observer/receipts` and
placement consumes `/uld_occ_observer/validity`. Their empty offered-QoS lists
are now explicitly recorded as inactive, while absent active topics and unexpected
publishers on those inactive topics still reject collection. The first rehearsal
had incomplete raw-ring preservation; its failure is retained. Exception handling
now attempts one diagnostic flush before owned teardown. Ten capture/provenance
controls validate the new gate, including missing-active and unexpected-inactive
publisher cases. This changes no robot behavior and consumes no scored box.
