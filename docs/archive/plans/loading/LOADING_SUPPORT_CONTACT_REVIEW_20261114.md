# Offline support-contact model review before changing production admission

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-SUPPORT-CONTACT-REVIEW
- owner: eng/codex/gpt-6
- generation: 1
- base_revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- scope: measured case replay and declared synthetic contact semantics; no product change

## Decision being evaluated

Question sent to user: lower ledges/holes do not contact a horizontal box bottom;
require actual same-layer area >= existing0.6 and centre projection within the
convex supporting polygon. Native-map heights are upper voxel faces; equality
within existing numerical1e-9m is representation handling, **not** calibrated
sensor error. Do not infer unseen support or subvoxel physical slope. This is an
offline proposed rule until user response/review. No perception/margin/trajectory
or default policy change in this task.

Retain existing known-volume, hull, unknown, penetration and actual/native motion
gates. A lower ledge may be excluded from contact area but remains an obstacle
at its actual map cells; no erosion or deletion. Area uses exact overlap between
the continuous rotated rectangular footprint and native cells. The supporting
polygon is the convex hull of the clipped contact patches, not the centre pixel.

## Workload and acceptance

Production/run.sh pinned build36 Python/numpy/scipy, no live ROS/simulation.
One deterministic pass at final review-script hash; failing attempts get fresh
suffixes and durable exact inputs before repair. Work counts/revision/dirty state/
elapsed and source inputs recorded. Evidence limit128MiB this task; old CDRs
referenced with hashes, no copies of1GB run.

At native1cm and2cm, physical directed headings0/90/180/270:
1 fully planar contact => pass;
2 one4cm lower cell with sufficient remaining planar area => pass;
3 centred bounded hole leaving >=60% planar contact => pass if centre in support hull;
4 a broad lower ledge leaving <60% contact => refuse insufficient_contact;
5 sparse four-corner contacts => refuse insufficient_contact even if hull contains centre;
6 unsupported target height above all cells => refuse insufficient_contact;
7 resolvable ramp whose highest bin covers <60% => refuse insufficient_contact;
8 higher occupied cell => refuse penetration;
9 unknown support within footprint => refuse unknown;
10 all unknown/no support => refuse unknown/insufficient, never pass.
Required >=1 sample per case/resolution/heading (80 total), all expected verdicts,
and exact contact-area/check inputs retained. AND is constructed-rule conformance,
not a production reliability gate. Zero samples/not executed = not_evaluated.
Include a below-native-resolution slope indistinguishable from its quantized
flat map: label physical tilt **not_evaluated**, never claim it was rejected.

Original run13 replay: exact34 retained leases/6 revisions × predicted/actual
dimensions =12. Original predicate still evaluated, hashes validated. Compare
proposed contact area/polygon independently; selected target should have >=60%
same-layer support and inside polygon in all recorded versions if the raw maps
actually support that statement. Otherwise report counterexample; do not fix
maps/expected values to force it. This case is an observed-map geometric analysis,
not proof of actual physical stability/continuous collision freedom or3box success.

Exact procedure: create focused support_contact_review experiment scripts under
docs/status/evidence/loading_tolerance_go/20261114/support_contact_review/; run
`scripts/production/run.sh /usr/bin/python3 .../run_cases.py --output CASE_DIR`,
then original retained-lease replay through a source-independent review adapter
with new output path. Preserve inputs/results/runtime import paths and script
hashes. Production source/build hashes must remain unchanged throughout this unit.

## Dump matrix and next decision

Case input JSON/NPZ contains declared native grid, pose,size, mask/heights and
known flags; output has area/ratio/centre-in-hull/reason. On failure freeze full
finite grid and expected vs actual, traceback, command and all hashes (T2<=8MiB
per case; T1<=16KiB). Original case uses its hash-bound lease/page pointers.
No lost/truncated data counts as a valid result. Keep all failures.

Write report and role note with direct observations/source mechanisms/hypotheses
separate. Only after review should a successor implementation freeze exact native
height semantics, shared Compute/prepare/runtime behavior, tests and live gate.
Current failed run13, historical envelope issue, active-view and G/O remain open.
