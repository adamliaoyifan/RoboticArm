# Closed execution wall-clock and simulation-clock analysis

The original3 driver execute times **203.219 / 311.358 / 325.511 seconds** are
whole operation intervals. The six prepared transport trajectories total only
**31.604 / 93.502 / 112.679 seconds**, and execution also includes three new
post-place observation motions, fresh validation before every leg, attachment
and release barriers, map capture/coverage checks and bookkeeping. Subtracting
trajectory duration from driver time does **not** produce an RTF measurement.

This analysis covers completed coverage1 (one box) and original3 (three boxes),
using their closed official `audits/<case>/timing.json`, audit identity files and
the necessary execution journals/joint-guard snapshots. It does not read the
metrics streams, run ROS/RPC/native code or touch the live seed0 simulation.

## Clock and motion evidence

- **Plan** is recorded trajectory `time_from_start`. The six prepared plan
  durations match the six dispatched leg durations for each of the four boxes.
- **Action host interval** is the recorded MoveIt dispatch to terminal receipt.
  Every one of the 36 actions has one FJT feedback group matched by time and
  canonical joint names; this is the official reporter's association, not UUID
  equality between MoveIt and FJT. The interval includes action transport and
  terminal handling. It is an observed motion-owned interval, not an exact
  measurement of when joint velocity first became nonzero or finally zero.
- **ROS clock bracket** uses the explicit `clock_ns` in the measured-joint
  guard immediately before dispatch and immediately after terminal. Its host
  endpoints bracket the action. The joint sample's own stamp is also retained.
  These are direct paired-clock measurements, not planned-duration ratios.
- **Stage** host/ROS spans use consecutive recorded stage checkpoints. The
  last exploration stage has no terminal ROS timestamp, so complete execute
  ROS duration remains unknown. Return has host/FJT coverage, but no planned
  return duration or paired ROS endpoint in these inputs; both remain unknown.

## Main comparison

All numbers below are seconds. The two actual-action columns are disjoint
interval unions. “Other execute” is the complement inside the driver interval;
it is not claimed to be one measured subsystem.

| Case/box | Six-leg plan | View plans | Six-leg action host | View action host | Other execute host | Driver execute host |
|---|---|---|---|---|---|---|
| coverage1/1 | 123.930 | 15.621 | 124.351 | 15.800 | 124.560 | 264.711 |
| original3/1 | 31.604 | 35.572 | 31.977 | 35.808 | 135.434 | 203.219 |
| original3/2 | 93.502 | 88.925 | 93.883 | 89.503 | 127.972 | 311.358 |
| original3/3 | 112.679 | 60.808 | 113.307 | 65.972 | 146.233 | 325.511 |

For original3 the nine-action plan sums are 67.177 / 182.427 / 173.487 s,
while their actual action unions are 67.785 / 183.387 / 179.278 s. Most of the
gap to driver execute is outside those action intervals. The third box does
show slower ROS advancement during later motions; that effect is measured
separately below rather than used to explain all 146.233 s of other work.

## Non-overlapping host partition

These five columns partition “Other execute” above. Stage intervals do not
overlap. Actions were removed from their containing stages, then all remaining
intervals were unioned. Together with both action columns, the partition closes
to every driver execute duration within 1 microsecond.

| Case/box | Six-leg stages, other work | Explicit admission/barrier validation | Attachment/release barriers | Post-place stages, other work | Driver outside recorded stages |
|---|---|---|---|---|---|
| coverage1/1 | 64.936 | 25.198 | 8.426 | 25.964 | 0.036 |
| original3/1 | 66.384 | 23.047 | 8.626 | 37.339 | 0.038 |
| original3/2 | 68.248 | 27.393 | 8.578 | 23.712 | 0.041 |
| original3/3 | 73.238 | 29.681 | 8.655 | 34.615 | 0.044 |

“Six-leg stages, other work” includes pre-dispatch current scene/map capture,
suffix validation, subsequent source and joint guards, serialization and other
owner work. The final retreat stage also contains work after its terminal,
including settling, world finalization and initial observed-release checks.
Stage labels are checkpoint scopes, so that column is not all native validation.
The explicit validation column includes initial admission, validate_start,
validate_attached_suffix, and apply_release_and_validate_retreat; the latter
also includes the collision-world update. Post-place stages include view
planning/certification, source-change refusals/retries, settling and capture.

## Child measurements: do not add to their parents

| Case/box | Attach RPC host | Release RPC host | Joint settle sample unions | Stable→view observation unions | Native suffix RPC unions |
|---|---|---|---|---|---|
| coverage1/1 | 3.680 | 1.951 | 3.012 | 9.708 | 10.366 |
| original3/1 | 3.585 | 2.202 | 3.018 | 10.240 | 4.422 |
| original3/2 | 3.360 | 2.286 | 3.010 | 9.734 | 5.079 |
| original3/3 | 3.643 | 2.133 | 3.255 | 10.512 | 7.480 |

Attach/release values are `confirm_attachment_request→response` and
`confirm_release_request→response` journal intervals. They measure the service
round trip and its effect confirmation, not isolated valve-switching latency.
The `stationary_vacuum_request/response` receipt copies are deliberately excluded
from duration calculation because source shows both are recorded after the RPC.
Attachment/release parent barriers are about 8.4–8.7 s; they also contain the
explicit joint settling holds and effect-side qualification/world work.

Each box has six settled windows measured from first retained fresh joint sample
to the explicit stable flag. They exclude waiting before the first sample.
Stable→view-observation intervals cover the three recorded post-place view
captures and coverage checks (about 9.7–10.5 s per box); they are children of
post-place stages, not separate time to add again. They do not isolate pure
sensor latency or prove a global map-convergence duration. Exact raw source
receipts and settle ROS stamps are retained in `summary.json`.

There are nine recorded native suffix RPC pairs per box: six leg checks plus
three explicit validation barriers. Additional source/refusal verdicts can occur
without issuing a native call. Native RPC time is a child of the broader
revalidation workflow. Observer RPC interval unions below are another measured
subset; Python scene construction, serialization, contact checks and other
gaps are not relabeled as pure native or pure observation waiting.

## Per-leg and observation breakdown

Each row's pre-dispatch + action + post-terminal host spans equals its parent
stage. The two RPC columns are children of pre-dispatch, not extra columns to
add to stage elapsed. All durations remain in their named clock domains.

### coverage1/1

| Leg | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Native suffix RPC within pre-dispatch s | Observer RPC union within pre-dispatch s |
|---|---|---|---|---|---|---|
| 0 align | 8.772 | 8.811 | 8.815 | 0.017 | 1.698 | 0.627 |
| 1 pick_contact | 2.718 | 2.766 | 12.846 | 0.015 | 1.735 | 0.708 |
| 2 pick_lift | 3.027 | 3.060 | 9.096 | 0.018 | 1.516 | 0.447 |
| 3 carry | 105.803 | 105.972 | 10.953 | 0.022 | 1.432 | 0.784 |
| 4 place_release | 1.601 | 1.667 | 10.759 | 0.023 | 0.299 | 0.772 |
| 5 place_retreat | 2.009 | 2.075 | 8.408 | 3.964 | 0.227 | 0.536 |
| Post-place view | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Guard-bracket ROS clock s |
|---|---|---|---|---|---|
| interior_probe_07 | 5.238 | 5.316 | 2.640 | 5.447 | 5.326 |
| interior_probe_04 | 6.825 | 6.872 | 2.610 | 5.916 | 6.884 |
| interior_probe_01 | 3.558 | 3.612 | 5.530 | 3.821 | 3.629 |
### original3/1

| Leg | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Native suffix RPC within pre-dispatch s | Observer RPC union within pre-dispatch s |
|---|---|---|---|---|---|---|
| 0 align | 2.367 | 2.408 | 7.485 | 0.018 | 0.683 | 0.537 |
| 1 pick_contact | 2.613 | 2.662 | 12.170 | 0.017 | 0.631 | 0.787 |
| 2 pick_lift | 2.931 | 3.011 | 7.406 | 0.017 | 0.556 | 0.428 |
| 3 carry | 19.830 | 19.909 | 12.364 | 0.020 | 0.494 | 1.011 |
| 4 place_release | 1.834 | 1.913 | 11.746 | 0.021 | 0.310 | 0.850 |
| 5 place_retreat | 2.029 | 2.074 | 9.176 | 5.944 | 0.246 | 0.560 |
| Post-place view | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Guard-bracket ROS clock s |
|---|---|---|---|---|---|
| interior_probe_07 | 3.045 | 3.112 | 2.621 | 5.718 | 3.124 |
| interior_probe_05 | 17.526 | 17.617 | 2.632 | 5.848 | 17.622 |
| interior_probe_03 | 15.001 | 15.079 | 16.106 | 4.415 | 15.091 |
### original3/2

| Leg | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Native suffix RPC within pre-dispatch s | Observer RPC union within pre-dispatch s |
|---|---|---|---|---|---|---|
| 0 align | 54.721 | 54.811 | 9.677 | 0.017 | 0.946 | 0.532 |
| 1 pick_contact | 2.611 | 2.665 | 11.918 | 0.019 | 0.667 | 0.603 |
| 2 pick_lift | 2.934 | 3.015 | 9.241 | 0.018 | 0.603 | 0.407 |
| 3 carry | 29.452 | 29.511 | 9.080 | 0.019 | 0.538 | 0.450 |
| 4 place_release | 1.720 | 1.766 | 11.345 | 0.020 | 0.287 | 0.626 |
| 5 place_retreat | 2.064 | 2.115 | 9.164 | 7.730 | 0.228 | 0.624 |
| Post-place view | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Guard-bracket ROS clock s |
|---|---|---|---|---|---|
| interior_probe_02 | 60.150 | 60.470 | 2.898 | 5.409 | 60.230 |
| interior_probe_07 | 15.697 | 15.873 | 2.654 | 5.809 | 15.771 |
| interior_probe_01 | 13.078 | 13.160 | 2.783 | 4.159 | 13.162 |
### original3/3

| Leg | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Native suffix RPC within pre-dispatch s | Observer RPC union within pre-dispatch s |
|---|---|---|---|---|---|---|
| 0 align | 9.809 | 9.866 | 10.241 | 0.009 | 1.215 | 0.526 |
| 1 pick_contact | 2.721 | 2.772 | 13.102 | 0.017 | 1.142 | 0.752 |
| 2 pick_lift | 3.031 | 3.110 | 9.918 | 0.020 | 1.031 | 0.438 |
| 3 carry | 92.376 | 92.521 | 10.027 | 0.019 | 0.948 | 0.501 |
| 4 place_release | 2.048 | 2.111 | 15.100 | 0.020 | 0.349 | 0.902 |
| 5 place_retreat | 2.694 | 2.926 | 10.191 | 4.573 | 0.277 | 0.623 |
| Post-place view | Plan s | Dispatch→terminal host s | Stage→dispatch host s | Terminal→next stage host s | Guard-bracket ROS clock s |
|---|---|---|---|---|---|
| interior_probe_00 | 4.152 | 4.567 | 2.750 | 6.295 | 4.230 |
| interior_probe_04 | 10.157 | 10.928 | 2.891 | 12.500 | 10.241 |
| interior_probe_05 | 46.500 | 50.476 | 5.896 | 4.283 | 46.566 |

## Direct paired-clock measurements

The ratios here are ROS clock advance / host advance over the same guarded
motion brackets. Summation uses disjoint brackets. They are local clock-rate
observations with small guard/transport overhead, not whole-run RTF and not
proof of effective controller speed/acceleration limits.

| Case/box | Motion group | Guard host s | Guard ROS clock s | ROS/host |
|---|---|---|---|---|
| coverage1/1 | six legs | 124.408 | 124.297 | 0.999108 |
| coverage1/1 | three views | 15.849 | 15.839 | 0.999381 |
| original3/1 | six legs | 32.033 | 32.014 | 0.999416 |
| original3/1 | three views | 35.860 | 35.837 | 0.999366 |
| original3/2 | six legs | 93.943 | 93.887 | 0.999404 |
| original3/2 | three views | 89.545 | 89.163 | 0.995735 |
| original3/3 | six legs | 113.366 | 113.092 | 0.997586 |
| original3/3 | three views | 66.018 | 61.037 | 0.924550 |

The final original3 box has individual ratios approximately 0.934 on retreat
and 0.923 / 0.936 / 0.922 on its three observation motions. Earlier groups are
near one. This establishes a late local slowdown in simulated-clock advance;
the source of that slowdown is outside this finite diagnostic task.

## Return is outside execute

| Case/box | Return driver host s | FJT feedback host coverage union | Return planned s | Return ROS s |
|---|---|---|---|---|
| coverage1/1 | 34.686 | 31.301 | unknown | unknown |
| original3/1 | 19.564 | 16.100 | unknown | unknown |
| original3/2 | 25.847 | 22.200 | unknown | unknown |
| original3/3 | 38.132 | 34.151 | unknown | unknown |

Return FJT coverage spans first-to-last retained feedback samples inside the
return stage. It is a lower coverage window, not an exact action-terminal or
nonzero-velocity interval. The difference from the return parent remains
unpartitioned; no guessed settling or planning amount is assigned. Driver
prepare, execute and return are separate parent stages.

## Replay and limits

`analyze.py` is pure Python and reads only the bounded files named in
`input_manifest.json` (92 inputs, with SHA256/size).
It checks official timing hashes against case-gate identities and verifies the
stored/raw SHA of all 72 measured-joint guard records. `summary.json` preserves
host endpoints, per-stage ROS spans, all request/response pair boundaries,
motion/FJT joins, joint guards and explicit unknown fields. `write_report.py`
checks summary/input identities and prepared/dispatched duration equality.

Reproduce in a fresh analysis directory with the same relative layout using
`nice -n 19 python3 analyze.py`, then `python3 write_report.py`. No product change,
live re-run, success-rate estimate, hardware-motion claim or capacity conclusion
is made from these four completed boxes.
