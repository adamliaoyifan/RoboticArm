# Archived payload-overlap provenance

Exact provenance is recoverable. All 112 overlapping planes among the 192
archived targets overlap **unknown cells only**, under the archived 20 mm XY
and zero Z collision margins. There are 27,044 cell/plane incidences and 1,327
distinct overlapping native cells; sensor-occupied and structure counts are
both zero. The other 80 planes have no overlap in the audited payload/voxel
subset. These counts do not certify arm, static-world, IK, path, or carry
feasibility. An observation could classify unknown cells as occupied; this
result does not show that exploration cures carry failure.

## Identity proof

- The prepare capture contains all nine `ReadCells` pages: 549,450 cells,
  contiguous cursors, every status `OK`, final `done=true`. All responses have
  the lease's identical identity and validity generation 2: epoch 1, map revision
  39, observed revision 669, last integrated ROS stamp 43428000000 ns. The
  archived owner geometry and configuration hashes match that lease.
- State bytes hash `ad871f21c08011b1260035fbfece602729d8eec82836a8ab0823f768f5c5cf9a`;
  evidence-source bytes hash
  `364c770df40056dcb11f82d8f456391f93b2385fa9474b23086439f9a7f1a400`.
  Input receipts bind the capture boundary index, every decoded compressed/raw
  request and cell page, launch/configuration, prior overlap and review results,
  and frozen helper sources.
- The deterministic frozen blocked-run partition regenerates all 4,089 voxel
  collision-object IDs, poses and sizes in **each** of the four original scenes.
  Maximum geometry discrepancy is 4.441e-16. No scene substitution is used.
  Each plane's original scene CDR hash matches its independent review binding.
  Composing that scene's own attached object with that request's exact tool
  pose reproduces its audited payload center, orientation and size within
  1e-12. There are two distinct canonical attachment identities.
- Coalesced objects are decomposed into their original native cells; the
  same collision margins apply to each cell. Dilation distributes over this
  exact union. A vectorized 15-axis SAT uses the frozen scalar SAT's 1e-12
  tolerance; 250 seeded comparisons plus two analytic controls pass. The
  surviving per-plane cell IDs are preserved in `overlapping_cell_indices.npz`,
  indexed by `results.json`; `map_cells.npz` preserves states and provenance.
  This is a provenance refinement of the existing overlaps, not a native
  solver replay.

Grid: 75 x 99 x 74 at 0.02 m; container-absolute origin
[-0.745, -0.985, 0.53], index `x + nx*(y + ny*z)`. The capture's actual
world-from-container transform is translation [-1.5, 0.6, 0.0], yaw 3.1416 rad;
it comes from the capture's launch-bound scene configuration. It is a WORLD
transform, not the deployment container-in-base translation. Dimensions
remain sizes; cell Z coordinates are container absolute.

The whole captured map contains 478,076 sensor-free, 51,882 unknown, 3,742
sensor-occupied and 15,750 out-of-domain cells. No structure-source cells
occur in this archived map; zero structure overlap is a workload observation,
not a positive test of structure discrimination.

## Preserved evaluator correction

Attempt 01 stopped at an assumption that reserializing a ROS submessage would
reproduce the independent review's stored child hash (0.865 s, exit 1).
Its exact source is `join_provenance_attempt01.py`; its command and failure
log remain intact. A focused diagnostic (1.166 s, exit 0) showed that five
serializations of the unchanged world produced three byte hashes but exactly
one canonical decoded-field hash. The attached serialized hash was stable
within that diagnostic but differed from the older review value. No cause
for those differing byte encodings is asserted here.

The successful analysis (6.574 s, exit 0) retains the original full scene CDR
SHA as the authoritative source binding, uses canonical ROS field JSON for
child identities, and verifies each attachment's actual composed geometry.
All four scene worlds have the **same canonical field hash**, so the prior
review's four serialized-world hashes do not demonstrate four different
world geometries. The original four full scene hashes and two distinct
attachments remain individually bound. `serialization_diagnostic.json`
and preserved CDR copies make this limitation inspectable.

Three new offline commands used 8.604 s total, below 120 s. Native calls 0;
RPC calls 0; live/scored runs 0. Product revision remains
`9281eb37c0e8f174335b98dd421f5f85bd30dbeb`; no product or previous evidence
was changed. Scripts, commands, logs, input receipts and output SHA inventory
are in this directory. No additional provenance input is missing for this
specific payload/voxel join. Feasibility and exploration efficacy remain
not evaluated.

## Pointers

- `results.json`, `input_receipts.json`, `manifest.json`
- `join_provenance.py`, `join_provenance_attempt01.py`
- `check_submessage_serialization.py`, `serialization_diagnostic.json`
- `command01.json`, `command02.json`, `command03.json`
- `docs/status/evidence/g12_atlas_native_timing/20261124/plane_payload01.json`
- `docs/status/evidence/g12_atlas_review_audit/20261125/bindings.json`
- `docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1/runtime/prepare/boundaries.jsonl`
