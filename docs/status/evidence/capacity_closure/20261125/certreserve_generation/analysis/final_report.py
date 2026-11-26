"""Combine separately preserved owners; never manufacture a merged owner."""
import csv
import hashlib
import json
from pathlib import Path
import statistics

import yaml

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT/'final'
OUTPUT.mkdir(exist_ok=False)


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


original_path = ROOT/'audit_repair/original_owner_report/summary.json'
continuation_path = ROOT/'audit_continuation/evaluation/capacity_report/summary.json'
original, continuation = read(original_path), read(continuation_path)
assert original['verdict'] == 'FAIL' and continuation['verdict'] == 'PASS'
cases = [original['cases'][0]] + continuation['cases']
assert [c['id'] for c in cases] == ['seed0', 'seed1', 'seed2']
assert all(c['status'] == 'measured' and c['timing_coverage'] == 'complete' for c in cases)
assert read(ROOT/'audit_continuation/engineering/post_identity.json')['passed']
rows, stop_details, resources = [], {}, []
for case in cases:
    name = case['id']
    run = ROOT/'evaluation'/name
    manifest = read(run/'manifest.json')
    assert manifest['capture_complete'] and manifest['missing'] == [] and manifest['residuals_after'] == []
    timing_path = ROOT/'audit_continuation/evaluation/audits'/name/'timing.json'
    timing = read(timing_path)
    profile = yaml.safe_load((run/'input_profile.yaml').read_text())
    workload = profile['spawner']['sequence_ids']
    for box in timing['box_ledger']['boxes']:
        stages = box['stages']
        execution = [e for e in timing['execution'] if e['directory'] in box['execution_directories']]
        carry = [m for e in execution for m in e['motions']
                 if m['stage']['stage'] == 'execute_leg' and m['stage']['index'] == 3]
        rows.append(dict(case=name, box=box['index'], fixture_kind=workload[box['index']-1],
            status=box['status'], placed=box['placed'],
            measured_dimensions=box.get('measured_dimensions') or box['preparations'][0]['input']['measured_dimensions'],
            cycle_s=box['cycle_host_s'], prepare_driver_s=sum(stages.get('prepare',[])),
            prepare_rpc_s=box['prepare_host_s'], execute_s=sum(stages.get('execute',[])),
            return_s=sum(stages.get('return_pick_ready',[])), spawn_s=sum(stages.get('physics_spawn',[])),
            unassigned_s=box['unassigned_host_s'],
            carry_planned_s=carry[0]['planned_duration_s'] if carry else None,
            carry_action_s=carry[0]['actual_host_s'] if carry else None,
            timing_sha256=sha(timing_path)))
    final_preparation = timing['preparation'][-1]
    lo, hi = final_preparation['start_host_s'], final_preparation['end_host_s']
    native = [r for r in timing['native_boundaries'] if lo<=r['start_monotonic_ns']/1e9<=hi]
    from collections import Counter
    stop_details[name] = dict(search=final_preparation['search'],
        native_counts=dict(Counter(r['kind']+':'+str(r.get('reason', r.get('caller_reason'))) for r in native)),
        pickup_view_count=len(timing['pickup_view_execution']),
        pickup_view_submitted=sum(v['terminal']['submitted'] for v in timing['pickup_view_execution']),
        pickup_view_reasons=dict(Counter(v['terminal']['reason'] for v in timing['pickup_view_execution'])))
    samples = timing['resources']
    retained = sum(p.stat().st_size for base in (run,run.with_name(name+'_floor_provenance'))
                   for p in base.rglob('*') if p.is_file())
    active = [s for s in samples if s['processes']]
    resources.append(dict(case=name, retained_bytes=retained,
        peak_sum_process_rss_bytes=max(sum(p['rss_bytes'] for p in s['processes']) for s in samples),
        max_recorded_resource_sample_gap_s=max((b['monotonic_ns']-a['monotonic_ns'])/1e9
                                             for a,b in zip(active,active[1:])),
        resource_samples=len(samples)))

counts = [c['completed_boxes'] for c in cases]
progress = [json.loads(line) for line in (ROOT/'engineering/capacity_progress.jsonl').read_text().splitlines()]
gaps = []
for name in ('seed0','seed1','seed2'):
    stamps = [p['mono'] for p in progress if any(c['case']==name and c['exit_code'] is None for c in p['cases'])]
    gaps.extend(dict(case=name,seconds=b-a) for a,b in zip(stamps,stamps[1:]) if b-a>60)
result = dict(task_execution='complete_with_disclosed_monitoring_deviation',
    identity_capture='pass', main_product='coverage1_pass_original3_pass',
    capacity_measurement='three_finite_completed_prefixes', capacity_product='all_bounded_search_stops',
    product_revision='5219d0901ceb68b1f1b9906fd3b75fe7d8a9488e', judge_revision='d63ae797',
    cases=cases, observed_maximum=max(counts), minimum=min(counts), median=statistics.median(counts),
    physical_maximum='not_evaluated', reliability='not_evaluated',
    source_reports=[dict(path=str(p),sha256=sha(p)) for p in (original_path,continuation_path)],
    stop_details=stop_details, resources=resources, boxes=rows,
    monitoring=dict(recorded_inspection_gaps_over_60s=gaps,
        disclosure='Some manual inspection intervals exceeded60s; initial polls were not all persisted. Continuous runtime resource samples remain intact. Do not claim exact inspection cadence passed.',
        process_rss_semantics='sum RSS counts shared mappings, not unique physical RAM'),
    scoring=dict(main_attempted=4, main_completed=4, capacity_attempted=sum(c['attempted_boxes'] for c in cases),
                 capacity_completed=sum(counts), retries=0, seed1_preflight_failure_before_scoring=1),
    limitations=['simulation model only; no deployment geometry/physical capacity claim',
                 'three fixed sequences, no inferred population success rate',
                 'successful live certificates stayed within old slices; reserve boundary live not_evaluated'])
(OUTPUT/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
with (OUTPUT/'boxes.csv').open('w') as stream:
    writer=csv.DictWriter(stream,list(rows[0]));writer.writeheader();writer.writerows(rows)

lines=['# 当前策略闭环容量实测收口', '',
       '单箱与原三箱完整通过。三组混合序列分别完成 **3、1、2 箱**，最大实测连续完成前缀为 **3 箱**。',
       '三组都在下一箱准备阶段以 SEARCH_INCOMPLETE 停止；这不是 ULD 物理上限或“已满”证明。', '',
       '|序列|已完成箱型顺序|完成/尝试|停止箱型|准备停止原因|',
       '|---|---|---:|---|---|']
for c in cases:
    subset=[r for r in rows if r['case']==c['id']]
    lines.append(f"|{c['id']}|{' → '.join(r['fixture_kind'] for r in subset if r['status']=='complete')}|{c['completed_boxes']}/{c['attempted_boxes']}|{subset[-1]['fixture_kind']}|NATIVE_CAP（16/16）|")
lines += ['', '## 逐箱时间（秒）', '',
          '准备采用驱动阶段墙钟；RPC时间另列在CSV。各阶段嵌套，carry不能再次加到execute上。失败箱没有执行阶段；其placed未知标记原样保留。', '',
          '|序列/箱|状态|准备|执行|返回|全周期|carry计划/动作实测|', '|---|---|---:|---:|---:|---:|---|']
for r in rows:
    carry='—' if r['carry_planned_s'] is None else f"{r['carry_planned_s']:.2f}/{r['carry_action_s']:.2f}"
    lines.append(f"|{r['case']}/{r['box']}|{r['status']}|{r['prepare_driver_s']:.2f}|{r['execute_s']:.2f}|{r['return_s']:.2f}|{r['cycle_s']:.2f}|{carry}|")
lines += ['', '## 停止机制与优化边界', '',
          '- seed0第4箱、seed2第3箱：各16次局部检查均NO_PLACE_LOCAL_BRANCH，没有局部放置分支进入完整连接。仅证明已测试目标/抓取绑定下未找到分支，不证明全空间不可达。',
          '- seed1第2箱：3次LOCAL_PATHS_VALID；连接24次通过、13次DEADLINE，随后原生配额耗尽。错误名相同但证据链不同。',
          '- 三组共82次补视角动作请求，全部以无可定位测量缺口拒绝，0次提交运动。适合后续测量并修复无进展重复调用；不应把它计为新增观测。',
          '- seed0搬运计划50.25/100.65/151.73秒，动作实测接近计划。优化应先分离轨迹长度、时间参数化和复验成本，不能只增加执行超时或放宽碰撞约束。',
          '- 搜索配额/区域覆盖可能限制容量；下一项应对拒绝目标做同场景、同绑定的局部路径和连接分解，不以加预算或更换箱序替代因果验证。', '',
          '## 修复与证据纪律', '',
          '运行产品5219d090，原三箱与全部计分seed使用相同产品/策略。途中审计器把pickup_view_execute_goal当成ExecuteJointOperationV2；d63ae797改为精确动作类型并单列视角账本。30项定向测试、17项CLI控制通过。新审计完整复核原始输入；新冻结73270150仅继续未启动seed1/seed2，未重跑seed0。',
          '原owner BLOCKED及旧审计异常保留；续跑owner PASS表示两个有界案例已测完，不表示30箱全装入。新审计报告引用两个真实owner，没有伪造合并owner。原产品构建/429测试/303安装/native证据经完整身份校验复用；额外预演STARTUP_READY33.34秒。最终7605项保护输入无漂移，五个计分世界采集完整、拆栈无残留。',
          '认证预留时间修复有离线边界控制与原生六腿见证；本次成功live认证未越过旧切片，不能称其边界已live行使。更早FAIL、全局数值控制FAIL和not_evaluated均保留。', '',
          '## 资源与披露', '',
          f"启动前30箱投影67.92GiB通过；三组实际保留合计{sum(r['retained_bytes'] for r in resources)/2**30:.2f}GiB，均低于128GiB单案限额，没有资源停止。sumRSS峰值是共享映射重复计数，不是独占物理内存。",
          f"手工资源检查有{len(gaps)}个已记录间隔超过60秒，首次部分检查仅在工具记录中；不能声称人工检查周期完全达标。连续资源采样完整，详细间隔在summary.json。",
          '审计修复中两次测试启动错误、既有无效CDR测试fixture失败，以及便捷时间汇总脚本一次caller-only终态字段错误均保留/披露。便捷脚本不修改官方审计和产品判定。', '',
          '## 产物', '',
          '- `summary.json`：分列判定、真实owner报告绑定、停止原因、资源与监控偏差。',
          '- `boxes.csv`：逐箱实测尺寸、准备/RPC/执行/返回/carry时间。',
          '- `../audit_continuation/evaluation/audits/`：各案完整官方时间与身份账。',
          '- `../analysis/*_cycles.json`：逐模块时间区间和原生拒绝统计。',
          '- `../evaluation/{seed0,seed1,seed2}/`：原始CDR、地图、传感器窗、执行与物理记录。']
(OUTPUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(dict(counts=counts,maximum=max(counts),completed=sum(counts),attempted=sum(c['attempted_boxes'] for c in cases),inspection_gap_count=len(gaps))))
