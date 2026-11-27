"""Render interval tables; do not infer missing clocks or add nested intervals."""
from pathlib import Path
import hashlib
import json

OUT = Path(__file__).resolve().parent
manifest = json.loads((OUT/'input_manifest.json').read_text())
raw = (OUT/'summary.json').read_bytes()
assert hashlib.sha256(raw).hexdigest() == manifest['outputs']['summary.json']
summary = json.loads(raw)
boxes = [(case,box) for case,value in summary['cases'].items() for box in value['boxes']]


def union(intervals):
    merged=[]
    for a,b in sorted(intervals):
        if merged and a<=merged[-1][1]:merged[-1][1]=max(b,merged[-1][1])
        else:merged.append([a,b])
    return sum(b-a for a,b in merged)/1e9


def table(headers,rows):
    return '\n'.join(['| '+' | '.join(headers)+' |','|'+'---|'*len(headers)]+
                     ['| '+' | '.join(str(v) for v in row)+' |' for row in rows])


def label(case,box):
    return f"{case}/{box['index']}"


plans={}
checks=[]
for case in summary['cases']:
    path=OUT.parent/'audits'/case/'timing.json'
    raw=path.read_bytes()
    assert hashlib.sha256(raw).hexdigest()==manifest['inputs'][str(path)]['sha256']
    report=json.loads(raw)
    for box in summary['cases'][case]['boxes']:
        preparation=next(p for p in report['preparation'] if p['plan_digest']==box['plan_digest'])
        plans[(case,box['index'])]=preparation['trajectories']
        motions=[m for m in box['motions'] if m['stage']=='execute_leg']
        assert len(preparation['trajectories'])==len(motions)==6
        assert all(abs(p['duration_s']-m['planned_s'])<1e-9 for p,m in zip(preparation['trajectories'],motions))
        checks.append(dict(case=case,box=box['index'],prepared_plan_durations_equal_dispatched=True,
                           plan_digest=box['plan_digest']))
overview=[]
partition=[]
barriers=[]
clocks=[]
returns=[]
details=[]
for case,box in boxes:
    name=label(case,box)
    p=box['host_partition_s']
    total=box['driver_execute']['elapsed_s']
    movement=p['main_motion']+p['observation_motion']
    overview.append([name,f"{box['planned_main_s']:.3f}",f"{box['planned_observation_s']:.3f}",
        f"{p['main_motion']:.3f}",f"{p['observation_motion']:.3f}",f"{total-movement:.3f}",f"{total:.3f}"])
    partition.append([name,*[f"{p[key]:.3f}" for key in (
        'main_leg_other','admission_and_barrier_revalidation','attachment_release_barriers',
        'post_place_observation_other','driver_outside_stages')]])
    attachment=next(r['host_s'] for r in box['rpc_boundaries'] if r['kind']=='confirm_attachment')
    release=next(r['host_s'] for r in box['rpc_boundaries'] if r['kind']=='confirm_release')
    barriers.append([name,f"{attachment:.3f}",f"{release:.3f}",
        f"{box['joint_settling_union_host_s']:.3f}",f"{box['observation_check_union_host_s']:.3f}",
        f"{box['native_suffix_rpc']['union_host_s']:.3f}"])
    returns.append([name,f"{box['return_stage']['elapsed_s']:.3f}",
        f"{box['return_fjt_feedback_union_host_s']:.3f}",'unknown','unknown'])
    for category in ('execute_leg','observation'):
        rows=[m for m in box['motions'] if (m['stage']=='execute_leg')==(category=='execute_leg')]
        host=sum(m['guard_host_s'] for m in rows)
        ros=sum(m['guard_ros_clock_s'] for m in rows)
        clocks.append([name,'six legs' if category=='execute_leg' else 'three views',
            f'{host:.3f}',f'{ros:.3f}',f'{ros/host:.6f}'])
    legrows=[]
    for motion,plan in zip(box['motions'][:6],plans[(case,box['index'])]):
        stage=next(s for s in box['stages'] if s['start_host_ns']<=motion['start_host_ns']<=s['end_host_ns'])
        observer=[(r['start_host_ns'],r['end_host_ns']) for r in box['rpc_boundaries']
            if r['kind'].startswith('observer_') and r['start_host_ns']>=stage['start_host_ns']
            and r['end_host_ns']<=motion['start_host_ns']]
        legrows.append([f"{motion['leg_index']} {plan['name']}",f"{motion['planned_s']:.3f}",
            f"{motion['action_host_s']:.3f}",f"{motion['pre_dispatch_parent_host_s']:.3f}",
            f"{motion['post_terminal_parent_host_s']:.3f}",
            f"{motion['pre_dispatch_native_suffix_rpc_s']:.3f}",f"{union(observer):.3f}"])
    details.append(f"### {name}\n\n"+table(
        ['Leg','Plan s','Dispatch→terminal host s','Stage→dispatch host s','Terminal→next stage host s',
         'Native suffix RPC within pre-dispatch s','Observer RPC union within pre-dispatch s'],legrows))
    viewrows=[]
    for motion in box['motions'][6:]:
        viewrows.append([motion['stage'].split(':',1)[1],f"{motion['planned_s']:.3f}",
            f"{motion['action_host_s']:.3f}",f"{motion['pre_dispatch_parent_host_s']:.3f}",
            f"{motion['post_terminal_parent_host_s']:.3f}",f"{motion['guard_ros_clock_s']:.3f}"])
    details.append(table(['Post-place view','Plan s','Dispatch→terminal host s','Stage→dispatch host s',
                          'Terminal→next stage host s','Guard-bracket ROS clock s'],viewrows))

text=f'''# Closed execution wall-clock and simulation-clock analysis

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

{table(['Case/box','Six-leg plan','View plans','Six-leg action host','View action host','Other execute host','Driver execute host'],overview)}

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

{table(['Case/box','Six-leg stages, other work','Explicit admission/barrier validation','Attachment/release barriers','Post-place stages, other work','Driver outside recorded stages'],partition)}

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

{table(['Case/box','Attach RPC host','Release RPC host','Joint settle sample unions','Stable→view observation unions','Native suffix RPC unions'],barriers)}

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

{chr(10).join(details)}

## Direct paired-clock measurements

The ratios here are ROS clock advance / host advance over the same guarded
motion brackets. Summation uses disjoint brackets. They are local clock-rate
observations with small guard/transport overhead, not whole-run RTF and not
proof of effective controller speed/acceleration limits.

{table(['Case/box','Motion group','Guard host s','Guard ROS clock s','ROS/host'],clocks)}

The final original3 box has individual ratios approximately 0.934 on retreat
and 0.923 / 0.936 / 0.922 on its three observation motions. Earlier groups are
near one. This establishes a late local slowdown in simulated-clock advance;
the source of that slowdown is outside this finite diagnostic task.

## Return is outside execute

{table(['Case/box','Return driver host s','FJT feedback host coverage union','Return planned s','Return ROS s'],returns)}

Return FJT coverage spans first-to-last retained feedback samples inside the
return stage. It is a lower coverage window, not an exact action-terminal or
nonzero-velocity interval. The difference from the return parent remains
unpartitioned; no guessed settling or planning amount is assigned. Driver
prepare, execute and return are separate parent stages.

## Replay and limits

`analyze.py` is pure Python and reads only the bounded files named in
`input_manifest.json` ({len(manifest['inputs'])} inputs, with SHA256/size).
It checks official timing hashes against case-gate identities and verifies the
stored/raw SHA of all 72 measured-joint guard records. `summary.json` preserves
host endpoints, per-stage ROS spans, all request/response pair boundaries,
motion/FJT joins, joint guards and explicit unknown fields. `write_report.py`
checks summary/input identities and prepared/dispatched duration equality.

Reproduce in a fresh analysis directory with the same relative layout using
`nice -n 19 python3 analyze.py`, then `python3 write_report.py`. No product change,
live re-run, success-rate estimate, hardware-motion claim or capacity conclusion
is made from these four completed boxes.
'''
(OUT/'REPORT.md').write_text(text)
(OUT/'report_checks.json').write_text(json.dumps(dict(prepared_dispatched_duration_checks=checks,
    report_sha256=hashlib.sha256(text.encode()).hexdigest()),indent=2)+'\n')
print('wrote REPORT.md and report_checks.json')
