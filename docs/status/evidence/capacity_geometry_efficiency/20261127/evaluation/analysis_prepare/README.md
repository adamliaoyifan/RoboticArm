# Coverage1 completed Prepare analysis

The **609.830531 s** driver Prepare stage contains **2.228898 s before the
request**, **607.585214 s between recorded request/response**, and **0.016420 s
after the response**. This analysis consumes only that completed Prepare and
its captured boundary journal. It does not rescore, inspect execution success,
read full runtime metrics, or call a native service.

## Why it took this long

The first certified incumbent appeared **54.430862 s after the request**.
Search continued for **552.141523 s after that first certificate**, ending at
`BRANCH_CAP`: 32/32 branches, 19/64 native candidate credits, 15/32 positions.
The improvement deadline still had **18.144467 s** remaining; the trace therefore
establishes branch exhaustion, not a 1,200-second request timeout.

The largest measured stage was `carry_connection`: 24 attempts covering
**511.774893 s**, including **471.315185 s after the first certificate**. These
are interval unions, not sums added to their parent. `whole_preparation` covers
604.056608 s and contains those stages.

| Recorded stage | Attempts | Full request union (s) | First-certificate-to-search-end union (s) |
|---|---:|---:|---:|
| Carry connection | 24 | 511.774893 | 471.315185 |
| Whole-chain certification | 13 | 29.225750 | 26.967687 |
| Candidate scene construction | 19 | 24.625709 | 23.430729 |
| Atlas augmentation | 19 | 15.920072 | 14.919633 |
| Local paths | 19 | 8.569487 | 8.103145 |
| Candidate prefilter | 19 | 2.182445 | 2.091804 |

The union of all recorded intervals covers 607.153078 s of the request window;
0.432136 s is unassigned. Nested intervals have 599.392798 s of overlap, so adding
all stage durations would substantially overcount. The trace does not provide
a CPU-versus-wait decomposition inside carry connection.

## Observed improvement

Ten certified score records produced three incumbent selections, including the
initial solution. The final winner appeared at **479.609638 s**, followed by
**126.962747 s of search with no further incumbent change**.

| Incumbent | Request-relative time (s) | Observed grid-face side gap (m) | Planned motion duration (s) |
|---|---:|---:|---:|
| First | 54.430862 | 0.093399558 | 145.959280 |
| Second | 349.642245 | 0.093399558 | 133.620294 |
| Final / issued | 479.609638 | 0.090154712 | 123.930392 |

First versus final preserves floor/support/depth region, zero hull-boundary
overlap, remaining rectangle **3145 cells**, connected opening **5764 cells**,
**5 fragments**, and zero layout expansion. Changed recorded fields are:

- Side-gap ranking: reduced by 0.003244846 m.
- Side-alignment overlap ranking: increased by 0.000422392 m.
- Hull wall-gap ranking: reduced by 0.003244846 m.
- Planned trajectory duration: reduced by **22.028888 s**, about **15.1%**.

The final selection record attributes the previous eligible certificates'
exclusion to `neighbor_gap`. The trace's actual `gap_source` is
`observed_occupied_grid_face`, not the `hull_bound_hint` fallback. The frozen
implementation derives this from exposed faces of surface cells marked occupied
above the candidate bottom. It has no cargo-object/owner label. In this first-box
case, the 3.245 mm change **cannot be described as actual inter-box clearance
improvement**; the occupied face's physical identity is unknown from these
records. Planned motion reduction is also not measured execution-time saving or
evidence of improved capacity.

## Prefilter and native accounting

There were **19 candidate prefilters, zero refusals and zero slice deferrals**.
The boundary metadata independently records 19 prefilter checks with
`native_submitted=false`, then 19 solve checks with `native_submitted=true`;
all report `NO_PROVEN_TARGET_COLLISION`. The duplicate checks are diagnostic
work, not 38 native calls. This Prepare did not demonstrate a rejected-target
RPC saving.

The 19 native candidate credits match 19 scheduled candidates, 19 local-path
attempts, and 19 local request/response/terminal records. Candidate credits do
not count all lower-level service requests:

| Native boundary | Requests | Responses | Caller terminals |
|---|---:|---:|---:|
| Local paths | 19 | 19 | 19 |
| Connection | 192 | 192 | 0 |
| Aperture IK | 1727 | 1726 | 1727 |
| Atlas IK | 51 | 51 | 51 |
| Certification | 13 | 13 | 13 |

One aperture request has no response record inside the completed Prepare
window; no native-completion result is invented for it. The caller's final
`outstanding_rpc_at_response` is empty. The 418 `aperture_ik` trace events
(396 `NO_VALID_IK`, 22 `CANCELLED_OR_DEADLINE`) are recorded refusal events, not
the total request count. Connection has no terminal-row instrumentation in this
journal; zero terminals is not a claim of zero completed requests.

## Reproduce

`coverage1_driver_manifest.json` and `coverage1_prepare_boundaries.jsonl` are
verbatim snapshots of the two owner journals, captured for reproducibility
without changing them. The script uses the production evidence helper to
verify/decode the request, response and prefilter metadata. Its output binds
source, script, helper and frozen interpretation-code SHA256 values. Original
CDR files remain at their recorded coverage1 paths.

From any directory, choose a new output filename:

```bash
analysis_dir=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_prepare
PYTHONDONTWRITEBYTECODE=1 /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/python3 "$analysis_dir/analyze_completed_prepare.py" \
  --workspace /tmp/elfin-capacity-geometry-20261127 \
  --run /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/coverage1 \
  --manifest "$analysis_dir/coverage1_driver_manifest.json" \
  --boundaries "$analysis_dir/coverage1_prepare_boundaries.jsonl" \
  --response-file 0336_prepare_response.cdr --output "$analysis_dir/reproduced_new.json"
```

Three interval controls cover nested/clipped accounting, disjoint intervals and
reversed intervals. Both retained executions produced byte-identical JSON:
`coverage1_prepare_analysis.json` and `coverage1_prepare_analysis_reproduced.json`.
No frozen contract, engineering tool, product or existing bound result changed.
