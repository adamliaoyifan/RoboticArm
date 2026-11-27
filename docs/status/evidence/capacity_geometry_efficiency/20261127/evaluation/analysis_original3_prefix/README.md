# Original3: completed first-two-box prefix

This read-only diagnostic stops at the two completed digests in `capture.json`.
It does not wait for or analyze box3, run a native service, change scoring, read
the full metrics stream, or modify frozen files. Source snapshots and the output
bind 153 consumed input files by SHA256.

## Prepare timing and selection

Times are host monotonic. First-certificate times start at the recorded Prepare
request; the larger driver stage also includes work before sending the request.
Stage times below are clipped interval unions. They are not added to their
containing parent stage.

| Measurement | Box1 | Box2 |
|---|---:|---:|
| Driver Prepare stage (s) | 615.163242 | 600.125251 |
| First certificate after request (s) | 66.816902 | 51.038074 |
| First certificate to end of search (s) | 545.140500 | 545.833258 |
| Carry connection union (s) | 505.168367 | 476.565716 |
| Carry connection after first certificate (s) | 452.422316 | 442.717831 |
| Certified score records | 18 | 10 |
| Incumbents, including first | 4 | 2 |
| Final winner after request (s) | 564.307779 | 99.733493 |
| Search after final winner without change (s) | 47.649623 | 497.137838 |
| Native candidate credits used | 24/64 | 26/64 |
| Position credits used | 19/32 | 16/32 |
| Branch credits used | 32/32 | 32/32 |
| Recorded stop | BRANCH_CAP | BRANCH_CAP |

Box1's successive incumbent times were 66.817, 211.389, 348.215 and 564.308
seconds. Compared with the first, the final score has a remaining rectangle
of **2890 versus 2805 cells**, opening area **5774 versus 5729 cells**, and
planned motion **31.604 versus 97.351 seconds**. Its observed side-gap and hull
wall-gap ranks decrease by 3.760 mm, but side-alignment overlap decreases by
24.029 mm and layout expansion increases by 0.321884 m². These are mixed
recorded ranking changes, not an across-the-board packing improvement. The
final selection excludes the preceding eligible winners by `neighbor_gap`.

Box2 changes **only planned motion duration**, from **107.377 to 93.502 seconds**.
All geometry ranking fields remain equal between its first and final incumbent.
The final selection excludes the first certificate by `motion_duration`.
After this improvement at 99.733 seconds, another **497.138 seconds** produces
no winner change before branch exhaustion. Neither planned duration change is
a measured execution-time saving or proof of increased capacity.

## Prefilter and native accounting

Box1 performs 26 candidate prefilters, rejects two and charges 24 native
candidate credits. Both rejections have a `place_release` collision witness
against `placement-prior-occ-voxel-43`, with approximately 0.012091 m SAT overlap.
That obstacle is an OCC voxel object, not evidence of a previously placed box.
Box2 performs 26 prefilters, rejects none and charges 26 native credits. Neither
request records a prefilter slice deferral. Local request/response/terminal
counts agree with the charged credits.

Credits count candidate opportunities, not all internal native RPCs:

| Boundary | Box1 requests / responses | Box2 requests / responses |
|---|---:|---:|
| Local paths | 24 / 24 | 26 / 26 |
| Connection | 260 / 259 | 257 / 257 |
| Aperture IK | 1677 / 1676 | 1553 / 1552 |
| Atlas IK | 115 / 115 | 96 / 96 |
| Certification | 18 / 18 | 12 / 12 |

Missing response rows remain unknown native completion within the captured
request window; they are not invented successes or permanent unreachability.
The detailed output retains the stage unions, selection decisions and budget
receipt for each completed request.

## Executed issued-target nominal spacing

The stable Execute-owner `check_prepared_request` CDRs contain **71 copies for
box1 and 60 for box2**. Every copy agrees with its completed `plan_digest`, the
Prepare response, candidate ID, request ID, settled target and measured payload
dimensions. The active scene transform is SHA-bound to the frozen bundle.

The nominal footprints at those executed issued targets have **0.096075973 m
XY separation**, on the same floor support. Coordinates below are container
ABSOLUTE; dimensions are measured sizes, and support heights are floor-relative.

| Box | Container target centre (m) | Measured dimensions (m) | Floor-relative bottom |
|---|---|---|---:|
| 1 | (0.385000, -0.215000, 0.653532) | (0.495549, 0.371943, 0.247065) | approximately 0 |
| 2 | (-0.143955, -0.615367, 0.653580) | (0.495550, 0.370209, 0.247161) | approximately 0 |

This is the nominal measured-box gap derived from the **Execute-issued settled
targets**, not a sensor/Gazebo measurement of the physical boxes after settling.
The physical settled-mesh gap remains **not_evaluated** here.

The ranking's final `observed_side_gap_m` is **82.226 mm for box1** and
**73.850 mm for box2**, both tagged `observed_occupied_grid_face`. The ranking
extracts exposed occupied surface-grid faces above the candidate bottom, without
cargo object or owner attribution. Even with a previously completed box present,
the trace cannot identify that face as the previous box. Those values therefore
must not be substituted for the 96.076 mm two-target footprint gap.

## Reproduction and preserved inputs

`capture.json` binds verbatim driver/launch/execution-manifest snapshots and an
exact Prepare-journal prefix ending at box2's response. Original CDRs remain in
their owner directories. The script reads only the completed digests and those
captured execution directories; a later box3 cannot enter the analysis.

The script reuses the previously saved Prepare interval analyzer and the frozen
campaign report's Execute binding and nominal geometry helpers. Their exact
paths/hashes are in the result. It does not call either helper's whole-campaign
entry point or rescore candidates.

```bash
analysis_dir=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_original3_prefix
PYTHONDONTWRITEBYTECODE=1 /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 "$analysis_dir/analyze_prefix.py" \
  --bundle /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/contract/dispatch_bundle.json \
  --output "$analysis_dir/reproduced_new.json"
```

Three interval controls pass, and `result.json` and `result_reproduced.json` are
byte-identical. No full-runtime throughput, physical spacing accuracy, third-box
result or overall campaign verdict is claimed by this prefix diagnostic.
