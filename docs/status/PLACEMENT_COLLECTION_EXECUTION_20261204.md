# Placement evidence collection: execution generation 20261204

- status: bounded_collection_finished_contract_incomplete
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
controls, one independent voxel-margin control, and ten release/provenance tool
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

## Final collection result (2026-12-04)

The one shared five-box diagnostic completed **5/5**, ending with
`BOX_LIMIT_REACHED`, not container fullness. Frozen live revision is `88f271ec`;
source remained clean throughout. Total launcher wall was 5067.237 s, including
startup and closure. Teardown exited 0 with no remaining owned simulation processes.
No additional scored run was made. Native sample collection ran on `fe634c5d`;
subsequent changes concern diagnostic provenance and live capture wiring.

| Box | Prepare wall s | Execute wall s | Return wall s | First certificate from search begin s | Post-certificate search s |
|---|---:|---:|---:|---:|---:|
| 1 | 629.92 | 156.80 | 29.93 | 30.08 | 582.85 |
| 2 | 702.88 | 389.33 | 23.59 | 157.99 | 517.67 |
| 3 | 681.00 | 170.87 | 19.40 | 136.84 | 526.37 |
| 4 | 633.17 | 326.94 | 82.20 | 18.18 | 583.60 |
| 5 | 676.97 | 361.74 | 84.15 | 105.71 | 540.38 |

Search start is after driver prepare start; these columns cannot be summed as
independent phases. There were 25 complete certificate decisions and 18 actual
incumbent commits (6/4/2/3/3), reconciled with the original trace. 3753 work
begin/end pairs have no sequence gaps or orphan finishes. Cached consumers remain
separate from actual backend calls. Box 1 and box 4 still obtained layout changes
about 503 s after their first certificates. This observation alone does not select
a new improvement budget; full scores, noise and trajectory changes are separate
in `live_summary.json`.

### Captured and recovered data

- Historical 806 connection and 84 certification RPCs retain original identities.
  128 producer-label joins were corrected in `rpc_provenance02.json`; consumers
  cannot rename the call that produced a result. Original ledgers remain intact.
- All 80 search-certificate scores and adoption comparisons reproduced exactly;
  19 search incumbents, four valid search certificates without adoption. Four
  other certification RPCs belong to postprocessing: three valid, but only box 3
  was adopted in the returned trajectory. All five final semantic trajectory
  identities were matched. `certificate_reconciliation03.json` supersedes the
  earlier incumbent-only `certificate_adoption.json` for postprocess interpretation.
- Native matrix: 264/264 completed, 118 independently validated paths. EIT* off/on
  38/38 valid out of 66 each; RRTConnect off/on 20/22. Direct succeeds on eight
  cells per enabled backend, representing four distinct inputs. This stratified
  finite sample does not estimate population reliability or whole-operation speed.
- Historical and new runs each yielded 14 exact assembled maps: five last captured
  pre-release leases, five accepted-top leases, four next-prepare leases. There is
  no sixth box. Lease age is retained; a pre-release lease is not instantaneous.
- All five new release windows pass continuous-message gap <=1 s and latched
  sample availability checks. The bag contains 13,873,680,384 bytes. `ros2 bag info`,
  60 representative installed CDR decodes and depth-stamp TF lookups passed.
  Windows are centered on the recorded polling trigger, not an interpolated
  physical-release time. Event-channel loss freedom is not established by this check.
- Watched ROI: 430 cells, 43,171 observations, 318,300 selected endpoints and 4,023
  committed probability changes; no log-odds continuity errors. First-write and
  first-occupied references are indexed. Unchanged saturated rays, pre-mask points
  and historical first-write rays were not recorded by this mechanism.
- New exact suction capture exported five separate preparation fixtures. All five
  assemble through the actual installed fixture consumer; 673/673 compressed and
  raw payload hash checks pass. They do not replace the missing historical D inputs.
- Previous 588 historical refusals and 96 geometrically rejected reference points
  remain unchanged. No motion solve was issued for an inadmissible frozen reference.

### Health gate failure and remaining scope

**This live run is diagnostic-only.** The watched-cell recorder used 410.254 thread
CPU seconds (410.565 wall seconds), 8.10% of even the full 5067.237 s run denominator,
exceeding the 5% contract bound. The much smaller decision-event write fractions
(0.016–0.047%) do not cancel that failure. Per-request exclusive collector/hash cost
is incomplete. This run cannot establish performance improvement.

The complete 55-KR AND gate is **not passed**. `gap_closure.csv/json` has all 55 rows,
with cohort IDs, denominators, artifact hashes, methods and remaining fields;
`common_contract_audit.json` separately audits eleven shared requirements.

Explicit unresolved items:

1. Historical exact measured suction input was never captured: original D1–D5 x
   two seeds and G2–G4 x two seeds remain 0/10 and 0/6, unexecuted. Newly captured
   fixtures are a separate cohort, not replacements. No admissible frozen neighbor
   means C19 has denominator zero and C25 lacks its two-scene minimum.
2. Complete EMS/erosion/depth/support-rebind lineage and some generation timestamps
   remain absent. Boundary logs cannot prove the first module that omitted a point.
3. Internal first-solution callback time and split RPC queue/serialization/receive
   intervals remain unavailable. Solver-return timing is not first-solution timing.
4. Full observed box pose, stable physical-reference/actual collision-shape
   qualification and four-source face-gap comparison remain incomplete. Existing
   reference capture audit passed 745 raw records; that does not qualify face gaps.
5. Full edge-overlap/hull witness attribution, raw mask/ray attribution outside the
   retained windows, and per-class diagnostic parity across all ten/eight named
   controls remain partial. 117 relevant passing controls are not a substitute.
6. Legacy source RPC captures still repeat full scene bytes. No historical records
   were deleted or rewritten to claim complete unique-blob storage.

Evidence root (primary workspace):
`docs/status/evidence/placement_decision_collection/complete_20261204/`.
Analysis scripts and their output identities are preserved there. Product behavior,
geometry, ranking, budgets and default policy were not changed by this collection.

### Final response archive and delivery index

The new live response archive contains 798 connections and 64 certification RPCs;
all connection diagnostics are present and identity/counter checks report zero
errors (`live_archive01/summary.json`). Its 31 selected edges are an exported index
only: no second connection matrix was run. Historical matrix remains the original
33-input/264-cell workload.

`delivery_manifest.json` binds the final metric tables, summaries and analysis
scripts by SHA256. It declares `complete_required_contract=false`. All evidence
remains local; this task did not merge, push or delete archived data.
