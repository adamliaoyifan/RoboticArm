"""Wall-clock accounting for preflight; reference motion durations excluded."""
import json


TOP_LABELS = {
    'grasp_preparation':'箱体与吸取候选准备',
    'pick_initialization':'抓取模型初始化/复用',
    'pick_compute':'抓取轨迹计算与验证',
    'place_initialization':'放置模型初始化/复用',
    'place_compute':'翻转/放置/返回计算与验证',
    'imports_exports':'模块导入与结果保存',
    'startup_dispatch_other':'进程启动、通信与其余调度',
}


def partition(total, parts, residual='other'):
    parts = {k:max(0.,float(v)) for k,v in parts.items()}
    accounted = sum(parts.values())
    # A parent duration must contain its children. Tiny floating point error is
    # tolerated, but never silently normalize a materially overlapping view.
    if accounted>total+1e-4:
        raise ValueError(f'Timing components overlap: {accounted} > {total}')
    parts[residual] = max(0.,total-accounted)
    return dict(total_s=total,parts=[dict(name=k,seconds=v,
        percent=100*v/total if total else 0.) for k,v in parts.items()])


def main_accounting(report, elapsed):
    parts=dict(grasp_preparation=report.get('grasp_preparation_s',0.),
               pick_initialization=0.,pick_compute=0.,place_initialization=0.,
               place_compute=0.,imports_exports=0.)
    for attempt in report.get('attempts',[]):
        for phase in ('pick','place'):
            value=attempt.get(phase,{})
            timing=value.get('timing_s',{})
            parts[phase+'_initialization']+=timing.get('initialization',0.)
            parts[phase+'_compute']+=timing.get('compute',0.)
            parts['imports_exports']+=timing.get('imports_exports',value.get('wall_s',0.))
    return partition(elapsed,parts,residual='startup_dispatch_other')


def phase_accounting(phase, result, elapsed):
    if phase=='pick':
        initialization=float(result.get('runtime_initialization_s',0.))
        compute=max(0.,float(result.get('wall_s',initialization))-initialization)
    else:
        initialization=float(result.get('initialization_s',0.))
        compute=float(result.get('compute_s',0.))
    return dict(initialization=initialization,compute=compute,
                imports_exports=max(0.,elapsed-initialization-compute))


def place_accounting(result):
    total=float(result['compute_s'])
    meta=result.get('placement_meta') or {}
    counters=meta.get('optimizer',{})
    algorithm=partition(total,dict(
        candidates_and_routes=counters.get('candidate_generation_s',0.)+counters.get('route_generation_s',0.),
        endpoint_ik=counters.get('endpoint_filter_s',0.),
        path_ik=counters.get('ik_s',0.),
        moveit_service=counters.get('moveit_s',0.),
        moveit_setup=counters.get('moveit_initialization_s',0.),
        fk_and_collision=counters.get('cad_s',0.),
        interpolation_retiming=counters.get('interpolation_s',0.),
        geometry_constraints=counters.get('geometry_constraints_s',0.)))
    actions=partition(total,meta.get('stage_timing_s',{}))
    return dict(algorithm=algorithm,actions=actions,
        note='Two alternative views of the same compute interval; do not add them together. Includes failed candidate attempts. All values are wall seconds, not reference motion durations.')


def emit_summary(say,index,rounds,out,wait_s):
    report=json.loads((out/'preflight.json').read_text())
    top=main_accounting(report,wait_s)
    details=dict(preflight_wall_s=wait_s,scope='Status line to preflight response; excludes recipe export, fresh perception, operator waits and physical motion.',
                 top_level=top)
    say(f'[{index+1}/{rounds}] 预检完成：{wait_s:.3f} 秒（本轮占比）')
    for part in top['parts']:
        say(f"  {TOP_LABELS[part['name']]}：{part['seconds']:.3f} 秒，{part['percent']:.1f}%")
    place=out/'place/result.json'
    if place.exists():
        result=json.loads(place.read_text())
        details['selected_place_compute']=place_accounting(result)
        algo=details['selected_place_compute']['algorithm']
        names=dict(moveit_setup='MoveIt首次启动',moveit_service='MoveIt服务',candidates_and_routes='候选/入口路径',endpoint_ik='终点IK',path_ik='路径IK',
                   fk_and_collision='FK/碰撞',interpolation_retiming='插值/重定时',
                   geometry_constraints='几何约束/FK',other='其余')
        say('  当前吸取方案的放置/返回计算内部（占其 %.3f 秒）：'%algo['total_s']+'；'.join(
            f"{names[p['name']]} {p['seconds']:.3f}秒/{p['percent']:.1f}%" for p in algo['parts']))
        actions=details['selected_place_compute']['actions']
        names=dict(outside_flip='舱外搬运翻转',entry_alignment='入口高度对齐',
                   inside_place='预插入/伸入/横移/下放',empty_return='空载返回',other='候选搜索及其余')
        say('  按动作段看同一计算时间（与上行不叠加）：'+'；'.join(
            f"{names.get(p['name'],p['name'])} {p['seconds']:.3f}秒/{p['percent']:.1f}%" for p in actions['parts']))
    pick=out/'pick/result.json'
    if pick.exists():
        result=json.loads(pick.read_text())
        details['selected_pick_compute_actions']=result.get('compute_actions')
    (out/'preflight_timing.json').write_text(json.dumps(details,indent=2,ensure_ascii=False))
    return details
