# Capacity g3 release contact provenance

This is a new offline engineering review. Q7 and its bound report remain unchanged.
No new live launch, scored retry, source/install change, safety relaxation or occupancy deletion.

## Observed

- Carry index3 first refused, then recertified and completed. Final stop is index4 before release: settled admission `edge_occupied_overlap`. The generic outer error is not the root cause.
- Frozen installed producer/consumer conversion replays seven admission snapshots. Surface/volume identity and reconstructed content digest match each recorded source. Penetration counts are 0,0,0,0,0,0,10; support ratio and unknown counts match in all seven. The last ratio is 0.9786720093671282, above 0.6; this is not a support-ratio deficiency.
- Ten final columns: (45,32),(46,33),(51,34),(52,35),(56,35),(57,36),(62,37),(63,38),(68,38),(68,39). All have a sensor occupied voxel at iz0 only, with surface height 0.02 m above the configured floor. Previous admitted map190 has no occupied voxel in these ten columns.
- Raw archived integrated clouds between the last accepted source and final refusal contain 78 endpoints in all ten cells: 19 Livox clouds, sim318.0–319.8s, map revisions213–231. Their stamped container-frame heights above the configured floor are 0.007456895–0.008393178m. All matching receipts precede final observed_revision4765; latest matched revision4604. No matching optical endpoint was found in this retained interval.
- The interval has 184 recorded integrated clouds (86 Livox,98 optical), all with resolvable acquisition TF. This is recorded coverage, not complete coverage of the entire carry interval: available clouds start at308.683s, while the earlier accepted source is271.4s.
- Offline vertical intersections with the frozen model show the visual floor around0.529004m and both collision floors0.528402–0.529005m. Endpoints are8.45–9.39mm above the visual surface and8.47–9.72mm above collision surfaces. Three analytic controls qualify the vertical intersection routine. This comparison is not a sensor-origin ray/first-hit test, nor proof of the physical reflector. Simulation model geometry is not independent deployment evidence.

## What remains unproven

The evidence connects sensor-marked endpoints to the same ten cells and the actual refusal. It does not reproduce the complete probabilistic update history or establish why endpoints lie above the floor. Competing explanations include rendered range error, sensor/world transform discrepancy, or a different reflecting surface. The voxel upper face alone cannot distinguish them.

Next: bind effective sensor SDF/URDF/extrinsics and actual simulated container placement; compare each recorded ray with its first mesh intersection and sensor range, retaining both TF and geometry identities. Check static-view timing/actual robot pose before claiming range bias. If archives cannot resolve a path, add targeted capture and qualify a non-scored control before any new capacity score. Existing measured structure association is a candidate only after its calibration coverage and raised-object negative controls are justified; do not insert an8mm/2cm deletion band.

## Reproducibility and attempts

Scripts beside this report execute under the frozen install, with explicit --case/--trace/--output arguments. Contact replay calls assemble_snapshot then the actual placement surface converter and HorizontalContactSupport. Hashes are checked for every consumed execution-journal artifact; the source content digest is independently reconstructed.

- attempt01 failed: selected the nearest surface read rather than the actual admission source. No result published; source and log preserved.
- attempt02 failed: direct legacy bridge skipped the typed consumer's explicit XY origin, yielding a support-ratio mismatch. No result published; source and log preserved.
- attempt03 passed using exact source identity and the complete installed conversion. No assertion was removed or threshold widened; seven recorded support results agree.
- endpoint attempt01 completed; mesh comparison attempt01 completed with3/3 analytic controls. These are offline analysis runs, not product samples.

Outputs: contact_columns.json, sensor_endpoints.json, mesh_floor_comparison.json. Historical first_boundary_review.json and all failed attempts remain available.

## Subsequent native controls (2026-11-25)

The open origin question above is now narrowed by a source-independent static
fixture. Two native runs completed once each (plane; plane plus30mm box), zero
product units and zero residual stacks. All78 associated archived endpoints map
to horizontal column359. The first offending cloud's four matched rays reproduce
within38–53 micrometres on the pure plane at the same sensor pose. All32 final
column ranges equal column358 within0.184 micrometres.

Pinned upstream6.6.4 source (commit9ee7e969f885dc75267404a01f1911bc511c94f1)
explains this signature: final texture-index clamp also subtracts one horizontal
step from its sampling angle; published XYZ still uses the final direction.
Thus the misbound range/direction is established in the static control and
matches this failure's rays. This does not claim that every other renderer
error is solved: the plane-edge fixture also exposes errors away from this
specific last column. The raised control retains22 analytically raised-box
rays; no low-height deletion was performed.

Sparse simulator/TF comparison additionally found exact container/base agreement,
micrometre-level settled link6 differences near316.6/326.7s, but14mm/0.077rad
at306.5s during motion. It cannot certify every cloud's physical pose. That
limitation does not explain the static fixture's repeated final-column error.

Proposed repair, arithmetic controls and remaining native qualification are in
RENDERER_REPAIR.md. No changed product install or scored run yet.
