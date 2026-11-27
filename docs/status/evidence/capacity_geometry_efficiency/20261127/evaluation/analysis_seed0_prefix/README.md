# Seed0 completed three-box prefix comparison

The captured new seed0 prefix and frozen G7 seed0 each contain **three completed
boxes**. This report compares those six completed Execute-issued settled targets,
with their measured nominal dimensions. It does not evaluate later boxes,
physical mesh clearance, future capacity or causal improvement. The live owner
continued independently; no analysis result was supplied to its online policy.

![Completed three-box target footprints](seed0_prefix.png)

The shaded floor is the active hull cross-section at container Z=0.53 m,
including its positive-Y chamfer (floor Y ends at 0.55 m). Its derived area is
2.28715 m². All six nominal targets have their measured bottoms on that floor.
World poses are transformed through each frozen active scene. Neither admission
poses nor unexecuted candidates appear in the figure.

## Completed nominal geometry

| Pair | G7 gap (mm) | New gap (mm) |
|---|---:|---:|
| 1–2 | 286.102 | 104.025 |
| 1–3 | 172.855 | 313.649 |
| 2–3 | 169.955 | 114.573 |
| Minimum | 169.955 | 104.025 |
| Median | 172.855 | 114.573 |
| Maximum | 286.102 | 313.649 |

| Box | G7 nearest-neighbor gap (mm) | New nearest-neighbor gap (mm) | G7 XY center (m), yaw | New XY center (m), yaw |
|---|---:|---:|---|---|
| 1 | 172.855 | 104.025 | (0.415977, 0.236638), 180° | (0.392218, 0.002929), 180° |
| 2 | 169.955 | 104.025 | (0.385000, −0.455000), −90° | (0.395082, −0.439051), 0° |
| 3 | 169.955 | 114.573 | (−0.285000, −0.235000), 180° | (−0.283694, −0.658345), 0° |

Every box's nearest-neighbor nominal gap decreases, while the 1–3 gap and the
maximum pair gap increase. The figure shows a different arrangement, not a
uniform reduction of all pair distances. Nominal grounded footprint utilization
is **26.365876% G7 / 26.310289% new** (areas 0.603027 / 0.601756 m²). Payload
measurements differ slightly between runs; this area fraction is not a count of
future reachable placements. Simulator reference and physical settled-mesh
clearance were not measured in this prefix analysis.

## Recorded remaining-space scores

These are the **final issued candidate's existing recorded scores**, without
rescoring. `rectangle` is the largest rectangle in the opening-connected 2D
free mask after the candidate footprint is removed; `opening-connected` is the
number of cells reachable in that mask from the scene aperture projection.
Both are snapshot-local geometry preferences, not arm-path or volume proofs.
Cell counts are directly comparable within one immutable request snapshot;
old/new observation masks and measured dimensions differ. Raw cross-run counts
cannot establish an O3 causal effect or future capacity.

| Box | G7 rectangle / opening-connected / fragments | New rectangle / opening-connected / fragments | G7 / new depth region | G7 / new observed OCC side gap (mm) |
|---|---|---|---|---|
| 1 | 3710 / 5856 / 4 | 2975 / 5823 / 5 | 0 / 0 | 320.669 / 73.884 |
| 2 | 3655 / 6042 / 6 | 3570 / 5443 / 13 | 0 / 0 | 262.156 / 70.991 |
| 3 | 1591 / 4781 / 14 | 2436 / 4724 / 18 | 1 / 1 | 124.823 / 83.417 |

All six final scores have zero hull-boundary count and the floor support layer.
The OCC side-gap field uses observed occupied-grid exposed faces above the
candidate bottom, with no box-owner identity. It is **not** a measured distance
to an already placed box. In particular, the first-box value cannot represent
an inter-box gap. The Execute pair distances in the first table are computed
independently from the six completed target geometries.

## Candidate changes and search time

Host monotonic times below use each completed request/response and its trace.
`First` is request to the first certified incumbent; `improve` is that incumbent
to `search_finished`. Prepare includes driver overhead. The columns are separate
boundaries, not summed parent/child stage durations. `Changes` excludes the
initial incumbent. Full candidate identities, intermediate incumbents, score
vectors and new selection traces are retained in `seed0_prefix.json`.

| Box | G7 prepare / first / improve (s) | New prepare / first / improve (s) | G7 / new changes | G7 / new stop |
|---|---|---|---|---|
| 1 | 598.329 / 60.623 / 534.475 | 608.357 / 54.706 / 550.349 | 0 / 0 | BRANCH_CAP / BRANCH_CAP |
| 2 | 537.380 / 37.087 / 496.788 | 613.173 / 22.181 / 587.754 | 3 / 2 | SLOTS_CAP / IMPROVEMENT_LIMIT |
| 3 | 806.985 / 410.522 / 392.437 | 772.904 / 340.068 / 429.395 | 1 / 0 | IMPROVEMENT_LIMIT / IMPROVEMENT_LIMIT |

For the **new** run, boxes 1 and 3 keep their first certified incumbent, so the
550.349 s and 429.395 s of subsequent search produce no change to the issued
candidate. Box 2 changes twice: first-to-final rectangle remains 3570, opening
count changes 5462→5443, fragments remain 13, OCC side-gap 73.138→70.991 mm,
wall gap 80.130→100.991 mm, layout expansion 0.599806→0.171226 m² and planned
motion duration 42.760→34.852 s. These are mixed score changes, not a measured
2.146 mm physical gap benefit. Its final winner remains unchanged for the last
331.140 s of search.

The new final selection traces record certificate counts **12 / 15 / 2** and
winner indices **0 / 10 / 0**. Box 2's 90-cell area bands include both its initial
and final winners (rectangle 3480–3570, opening 5372–5462); the final trace names
`neighbor_gap` as the distinguishing field for every other candidate left in
its area bands. This is the recorded decision, not a newly run ranking. G7
records incumbent changes but lacks certificate/selector traces; its full
certificate ordering and band decisions are **unknown**, not inferred as zero.

G7 box 2 changes depth region 2→0 and hull-boundary count 57→0, with rectangle
3796→3655, opening 5997→6042 and planned duration 100.056→58.509 s. G7 box 3
changes rectangle 1485→1591, opening 4749→4781 and planned duration
108.016→55.880 s. All other first/final changes remain in the companion JSON.

| New box | Prefilter attempts | Recorded rejected | Recorded deferred | Charged native local attempts | G7 charged native local attempts |
|---|---:|---:|---:|---:|---:|
| 1 | 21 | 0 | 0 | 21 | 23 |
| 2 | 66 | 43 | 4 | 19 | 44 |
| 3 | 12 | 0 | 3 | 9 | 17 |

For the new run, charged native credits equal scheduled candidates and recorded
`native_planner/local_paths` calls. Rejections/deferred records are not native
local attempts. These counts exclude separate connection, IK and certification
RPCs and do not establish that a lower local-call count caused lower wall time.

## Input boundary and reproduction

`capture.json` binds verbatim driver, launch and three completed execution
manifest snapshots per run with SHA-256 and size. The new captured completion
digests start `2a82f4ecfcf7169d`, `00994cdd8c40f88d`, `fe9bc8daf03df7ef`;
the old digests start `4fd8906da513e521`, `6bbe77306d839c62`,
`38b3c2b5e6818931`. The raw driver snapshot can contain pending-stage metadata;
the script applies the captured third-cycle end before opening any response.
It never opens a fourth-box CDR, future sequence, metrics stream or reference.

The frozen `engineering/campaign_report.py` supplies `Evidence`,
`bind_completed`, `commanded_layout` and the two frozen G7 geometry helpers.
The prior analysis script supplies score parsing and interval unions; G7's
missing selector trace is handled explicitly. Every completed digest must join
matching successful Prepare and Execute `check_prepared_request` plans, including
world target, payload measurements, request ID and candidate ID. All retained
Execute copies agree: G7 **61 / 62 / 61**, new **61 / 66 / 64**. The companion
binds **409** input hashes. `interpretation_sources.json` separately binds the
four frozen product files used only to explain recorded score semantics.

Run from the primary workspace, with a fresh absolute output prefix:

```bash
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/seed0-prefix-mpl \
  /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 \
  /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_prefix/analyze_seed0_prefix.py \
  --output-prefix /tmp/seed0-prefix-repeat
```

`verification.json` records two byte-identical JSON/PNG runs and three interval
accounting controls. The rendered PNG was inspected. Matplotlib's unavailable
Axes3D warning has no effect on this 2D plot. No frozen product, contract,
engineering helper or existing result was changed; no live/native call occurred.
