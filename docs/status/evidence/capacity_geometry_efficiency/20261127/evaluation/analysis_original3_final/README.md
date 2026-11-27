# Original3 complete old/new comparison

Both frozen G7 and the new run completed **3/3**, with `THREE_BOX_PASS`, complete
capture and no residual processes. This is a comparison of two finite three-box
cases, not a capacity maximum, reliability estimate or causal attribution.

![Completed Execute target footprints](original3_comparison.png)

The figure and editable `original3_comparison.svg` draw **only completed
Execute-issued settled targets and their measured nominal dimensions**. Every
completed digest joins matching Prepare and Execute-owner plan records. Active
scene transforms are checked against each frozen bundle. The shaded floor is
the active hull cross-section at container Z=0.53 m, including its positive-Y
chamfer: floor Y ends at 0.55 m, not the upper wall's 0.985 m. The derived floor
area is 2.28715 m². No unexecuted candidate or reference pose is drawn.

## Nominal target gaps and simulator reference

All distances below are XY distances between measured nominal footprints.
Reference values use the final simulator poses separately; neither column is
physical mesh clearance.

| Pair | G7 Execute nominal (mm) | New Execute nominal (mm) | G7 simulator reference (mm) | New simulator reference (mm) |
|---|---:|---:|---:|---:|
| 1–2 | 250.692 | 96.076 | 248.512 | 79.458 |
| 1–3 | 137.283 | 455.698 | 120.172 | 460.446 |
| 2–3 | 356.795 | 203.158 | 376.448 | 213.424 |
| Minimum | 137.283 | 96.076 | 120.172 | 79.458 |
| Median | 250.692 | 203.158 | 248.512 | 213.424 |
| Maximum | 356.795 | 455.698 | 376.448 | 460.446 |

The new minimum/median are smaller, while its maximum is larger. This does not
establish uniformly tighter packing. Nominal floor footprint utilization is
23.882974% old versus 23.752020% new. It measures the occupied nominal footprint
area of these three boxes; measured dimension differences affect it. It is not
a measure of how many future boxes fit.

The score's `observed_side_gap_m` remains a separate ownerless OCC-grid ranking
quantity. It cannot identify a particular previous box and is not substituted
for any pair distance in this report.

## Reference support-grouping limitation

The frozen helper's original reference outputs are retained verbatim in
`old_case.json` and `new_case.json` and inside the companion JSON. Its shared
metrics function uses `abs(bottom-floor)<=1e-6 m` for grounded footprints,
`bottom-floor>1e-6 m` for first-stacked, and `1e-8 m` to group equal supports.
Combining reference poses with measured nominal dimensions yields these bottom
offsets, which are not a qualified physical-contact or stack classifier:

| Box | G7 reference bottom − floor (mm) | New reference bottom − floor (mm) |
|---|---:|---:|
| 1 | 0.414384 | 0.471859 |
| 2 | 0.430527 | 0.424377 |
| 3 | 0.436181 | 0.411321 |

Consequently the original helper reports `floor_boxes=0`,
`first_stacked_box=1`, zero grounded utilization and no same-support pairs for
both references. **These reference support/floor fields are not qualified for
interpretation here**; they do not show actual stacking or an empty floor.
No threshold was changed. The companion's `simulator_reference_xy` independently
computes all three XY pair distances without support grouping and explicitly
leaves physical contact, stacking and mesh clearance unmeasured. The frozen
product, contract and helper remain unchanged; this is a disclosed report-layer
limitation.

## Official timing

`analyze_case` consumes existing official timing outputs and verifies the
report/run/driver/judge SHA bindings. It does not write those outputs or compete
with the case gate. Times below are host seconds. Native, observation and other
children overlap parent stages and are not added to them; detailed host/sim
values and partial coverage flags remain separate in the companion JSON.

| Box | G7 Prepare request | New Prepare request | G7 first certificate | New first certificate | G7 improvement search | New improvement search |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 597.118 | 612.879 | 21.648 | 66.817 | 574.423 | 545.141 |
| 2 | 595.208 | 597.909 | 62.971 | 51.038 | 531.165 | 545.833 |
| 3 | 608.807 | 707.103 | 43.506 | 279.103 | 564.210 | 427.029 |

Whole-run wall time is 2944.441 s old and 2968.464 s new. Prepare request totals
are 1801.133 s old and 1917.891 s new. These observed timings do not establish a
performance improvement or isolate a cause.

The new third box has four certified score records, two incumbents, and ends at
32/32 branch credits. Its carry-connection union is **617.771860 s**. Twenty-two
prefilter attempts reject four before charging 18 native candidate credits.
The final winner is followed by **135.375125 s** without a further change.
First-to-final ranking changes are mixed: remaining rectangle 1615→1887 cells,
opening 5487→5462 cells, depth region 1→2, grid side-gap 103.181→180.566 mm,
wall gap 400.512→70.220 mm, and planned motion 218.415→112.679 s. These are
recorded ranking/planned-motion values, not measured physical-gap or capacity
benefits. The first-two-box analysis remains in `../analysis_original3_prefix/`.

## Reproduce and verify

`compare_original3.py` calls the frozen `engineering/campaign_report.py`
`analyze_case`/`Evidence` APIs for only these two completed cases. It preserves
the original helper results, recomputes reference XY distances independently of
support grouping, and uses the earlier Prepare analyzer for box3. The companion
`original3_comparison.json` binds **431 input files** by SHA256, including exact
CDRs, scene/configuration, official timing reports, helper code and bundles.
Existing large timing files are hash-bound in place; no full metrics trace is
read. Both case snapshots must remain identical on reproduction.

```bash
analysis_dir=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_original3_final
MPLCONFIGDIR="$analysis_dir/.mplconfig" PYTHONDONTWRITEBYTECODE=1 /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 "$analysis_dir/compare_original3.py" \
  --new-bundle /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/contract/dispatch_bundle.json \
  --old-bundle /home/adamliao/work/elfin_humble_ws/docs/status/evidence/compact_capacity_exploration/20261126/contract_g7/dispatch_bundle.json \
  --output-prefix "$analysis_dir/reproduced_new"
```

Two runs produced byte-identical companion JSON and PNG; `verification.json`
records hashes. The PNG was visually inspected for geometry, labels, units and
scope. SVG contains equivalent vector geometry; generated metadata/element IDs
may differ. A Matplotlib warning about unavailable optional Axes3D appears in
the log; the requested 2D figure rendered successfully.
