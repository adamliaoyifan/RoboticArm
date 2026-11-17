"""Preserve the manually reviewed case families and exact source bytes."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

BASE = Path(__file__).resolve().parent
D = 'docs/agents/'
E = 'docs/status/evidence/'
rows = []

def case(number, dates, title, kind, roots, observation, mechanism, sources, commits=(), limit='本次未重跑历史产品案例；修复状态仅按所引记录，不代签当前分支。'):
    rows.append(dict(id=f'M{number:02}', dates=dates, title=title, classification=kind,
                     roots=roots.split(), observation=observation, mechanism=mechanism,
                     evidence_level='source_mechanism' if not sources else 'recorded_observation',
                     sources=sources, commits=list(commits), limitation=limit))

case(1,'10-17','相机内参与原生解析/渲染语义','product_contract','R1 R2',
     '先对齐Ogre2投影，再补原生SDF解析；XML里出现字段不能证明消费者读取了它。',
     '配置语法与原生消费者语义分离，文本存在检查不能验证投影行为。',[],['4e10529cf','0aa2be97e'])
case(2,'10-19','AB回放启动与API接线连修','harness','R1 R4',
     '启动参数后续纠正；服务等待缺spin线程；JSON规格重复写入。',
     '首次完整调用发生在昂贵启动后，静态参数、线程和API错误逐个浮出。',[],['bc6b2a426','3e03088d0','45e158f29'])
case(3,'10-19','合并丢失释放采集方法与节点I/O状态','integration_regression','R1 R3',
     '5f659恢复HEAD冲突解决中丢失的释放采集方法；4a4f记录16项地图live测试受节点状态丢失影响。',
     '按冲突块取一侧未保护另一侧的调用点与状态所有权；需要合并后的跨边界行为回归。',[],['5f659abda','4a4f652e5'])
case(4,'10-22','HANDOFF超时错误归因为执行器黑屏','diagnostic_rework','R5 R6',
     '回放显示144样本、末样本距截止17.3ms；正常执行器仍复现超时；清理前窗口记录箱体与link2接触。',
     '事后异常页脚被当作运行期首因，清理过早掩盖物理状态；新增保留窗口才区分竞争解释。',
     [D+'eng/2026-10-22_1440_phase2-executor-root-cause.md'])
case(5,'10-22..11-16','名义尺寸、保守包络与实际抓取的边界反复修补','product_contract','R1 R3',
     '11/16接口由保守尺寸替换名义box_wdh改为显式传geometry和map_source，不再将返回位姿重新映射。',
     '尺寸/位姿/安全包络承担了不同职责却通过同一尺寸字段和适配器隐式转换。',[],['9fd5829ed','01900d921','a2fdf8ce5'])
case(6,'10-24','耗时分桶重复累计','instrumentation','R6',
     'repaint区间同时落入books_s与other_s，段和对不上elapsed。',
     '嵌套耗时直接相加，未采用互斥区间或并集。',[],['5135ba7f2'])
case(7,'10-25','统计路径阻塞readiness与lease准入','product_performance','R4 R6',
     'b33提交将frontier计数向量化；同日query-only记录指出readiness/lease被统计工作阻塞。',
     '控制/查询准入与高成本派生统计耦合；延长等待不解决共享工作瓶颈。',
     [D+'eng/2026-10-25_1200_occ-query-only-g2.md'],['b33dda919'])
case(8,'10-26','缓存字典暴露可变别名','product_state','R1 R4',
     'as_dict返回memoized字典，调用者修改污染后续读取；修复为复制公开结果。',
     '缓存内部所有权和公开可变接口边界不清。',[],['d127cf922'])
case(9,'10-26','局部优化目标与2Hz吞吐能力不相容','measurement_scope','R6',
     '现有样本融合约755ms，已超过2Hz所需500ms服务时间；派生路径隔离不足以证明持续无丢弃。',
     '没有先做端到端服务率账单，局部节省被误当成整链容量。',[],['d127cf922'])
case(10,'10-27','同一事务二次refresh丢失dirty集合','product_state','R4 R2',
     '提交记录24格变化、相同新identity下副本仍旧数据却READY；改为事务内累计dirty直到offer接纳。',
     '逐refresh状态被错当作事务状态；身份一致不等于内容一致。',[],['9b440b2a5'])
case(11,'10-27','向量化miss破坏geometry lock','product_correctness','R1 R2',
     '批量路径未跳过锁定格，记录锁定logodds由3.5降至-0.55；补shadow和retract等价回归。',
     '性能优化只覆盖常规数值，没有覆盖状态、保护和回撤语义。',[],['24c779b12'])
case(12,'10-28..29','固定计划与重试边界反复补证','harness_measurement','R2 R6',
     '31测关闭两个反例后，仍需拒绝45ms提前重试代替50ms，1s调度宽限没有产品合同依据。',
     '运行器容差与产品门限混用，时间表的身份和实际触发边界未同时校验。',
     [D+'reviews/2026-10-28_1827_occ-g4b-fixed-plan-closure.md'])
case(13,'10-31','JIT遗漏核内时钟预算','product_correctness','R1 R2 R6',
     '受控时钟1ms预算/10ms消耗：参考EXHAUSTED而JIT OK；改为核内预算检查。',
     '优化等价只看结果与计数，遗漏deadline终态。',[],['310e2fd7d'])
case(14,'10-31','执行器用健康工厂覆盖真实拒绝输入','harness_false_pass','R2',
     '240条全拒绝或未知输入均判pass，并制造120条适配器未提供的健康查询。',
     '测试fixture进入真实组装路径，观察事实被默认成功替换；函数测试没有保护正式入口。',
     [D+'reviews/2026-10-31_1957_octomap-s2-g4-executor-review.md',E+'occ_octomap_repair_2cm_20261031/s2_g4_review/RESULTS.json'])
case(15,'11-01','S2 gen6预演与证据完整性漏检','harness_false_pass','R2 R3 R5',
     '缺30条回执仍PASS；3个预热帧混入评分；不存在输入加假SHA仍capture_complete/replay_possible=true；旧/tmp CLI也曾被测试默认调用。',
     '样本与输入全集来自被检结果自己，预演绕过正式调度；文件名存在替代实际字节/调用身份。',
     [D+'reviews/2026-11-01_1205_octomap-s2-gen6-review.md'])
case(16,'11-01..02','S2 gen9共享资源与完整区域反例','product_and_judge','R1 R2 R4',
     '共享cache72→144且最后残留72；外部48000B缓冲仍活却计0；1格冒充483516格区域仍PASS。',
     'move后判空导致对象重复add，buffer寿命长于cache；判官只核验自报cells。',
     [D+'reviews/2026-11-01_2110_octomap-s2-gen9-review.md',D+'discuss/2026-11-01_2111_octomap-s2-gen10-claude.md',E+'occ_octomap_repair_2cm_20261031/s2_gen9_review/RESULTS.json'])
case(17,'11-06','G2判官/合并器的结构与身份假通过','harness_false_pass','R2 R3',
     '完整CLI可把真实verdict嫁接到另一个只有PASS终态的账本；零/缺probes等可误过。',
     '路径标签、状态字符串和非空字典替代输入字节绑定与必需子步骤闭包。',
     [D+'reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md'])
case(18,'11-07','最小反例修好但完整契约仍可绕过','rework_and_evidence','R2 R3 R5',
     '0031记录缺fixture清单关闭known_ids校验、与自身比较测试清单摘要、重放缺输入等剩余反例。当前同路径RESULTS已是拒绝结果，与当时记录不同。',
     '单点修补未检查缺失/空集/正式入口退化；可变证据路径不能作为历史内容身份。',
     [D+'reviews/2026-11-07_0031_occ-g2-f01-f10-closure-review.md',E+'occ_grid_consumer_compat_20261105/review_113c03ae/RESULTS.json'],
     limit='当时坏输入通过由同期审查记录支持；当前RESULTS不能独立重建当时字节，何时/为何变化无法判定。')
case(19,'11-09','高度与绝对顶界同字段','product_contract','R1',
     'oracle期望绝对顶界2.01，solver期望高度1.48；K01曾将1.48传给oracle，顶界低0.53m。',
     '坐标与尺寸语义混用；现有低箱样本没激活潜在上层误拒绝。',[],['b2755861f'],
     limit='原提交明确run10/13目标未触发该阈值且修正后判词不变；不能声称已造成历史堆叠失败。')
case(20,'11-10','全绿报告仍PARTIAL或非零退出','harness_false_failure','R1 R2',
     '布尔true与PASS字符串混算；A0_verify_detail说明字符串被纳入门状态。',
     '状态与说明混在无schema字典；CLI退出与主报告不一致。',[],['27bea1230'])
case(21,'11-12','建立生产安装身份与导入检查','prevention_history','R3',
     '生产构建/安装回执和实际模块导入prefix/source字节检查被集中到scripts/production。',
     'HEAD不能代表实际执行文件；需要冻结并验证安装/脚本/配置闭包。',[],['7db985cb1'])
case(22,'11-12','实际typed消费者遗漏initial_empty来源','product_contract','R1 R2',
     'diagnostic_02准备拒绝initial_empty，typed转换器丢来源标签；旧dict solver测试不足以覆盖实际枚举入口。',
     '同一概念跨旧/新DTO转换丢语义，测试停在旧消费者。',
     [D+'eng/2026-11-12_2345_three-box-observed-g2.md'])
case(23,'11-13','发现服务名称代替控制器RPC就绪','startup_wiring','R2 R4',
     'readiness由服务发现改为实际controller-manager ListControllers成功应答。',
     '图上存在不代表服务可调用；确定性启动问题应在非评分阶段验证。',[],['de33db5e9'])
case(24,'11-13','只验轨迹结点未覆盖控制器插值极值','product_contract','R1 R2',
     '新增控制器插值区间速度/加速度多项式极值认证及结点内超限测试。',
     '规划样本点表示与实际控制器连续执行语义不等价。',[],['de9a34870'])
case(25,'11-14','选中帧/预选择失败的采集反复补齐','instrumentation_rework','R3 R5',
     'run15缺selected window仍INCOMPLETE；run16零选中改NOT_EVALUATED；补ROS shutdown后pending刷新和选择前异常输入留存。',
     '采集绑定成功选择而非失败边界，且刷盘时序晚于进程生命周期。',
     [D+'eng/2026-11-14_0555_loading-s2-preselection-capture.md',D+'eng/2026-11-14_0859_loading-s2-view-raw-acquisition-g2.md'],['539d415a8','d795292f6'])
case(26,'11-14','采集时刻精确TF晚到','perception_timing','R1 R4 R5',
     '深度/LiDAR处理增加有界精确时刻TF等待及拒绝/队列诊断，没有改成latest TF。',
     '消息到达次序与采集时间有效性不同，需要有界跨流join与明确失效。',[],['5dcf60bc6'])
case(27,'11-14','场景平台选择未传给真实Node','startup_wiring','R1 R2',
     '已复现stale simulation workspace拒绝；将选定平台绑定到实际segmenter Node并做source/installed行为验证。',
     '几何工具正确而实例化边界仍用旧默认；helper通过没有证明实际Node参数。',
     [D+'eng/2026-11-14_0618_loading-s2-sim-workspace-wiring.md'])
case(28,'11-15..17','候选优先级跨层丢失与未尝试被误解','planning_search','R1 R2 R6',
     '已有多次floor/depth/contact保留修复；11/17归档诊断仍见第三箱814底层未尝试即采用上层，固定实际抓取818格均未通过准入。',
     '生成器排序不等于抓取绑定后实际搜索机会；名义空间、准入和运动可达性必须分开追踪。',
     [E+'o_packing_diagnosis/20261117/REPORT.md'],['dc781a723','2ad10333f'],
     limit='重放只覆盖归档运行；不能声称当前所有分支仍有同一bug，也不能声称换排序即可落底层。')
case(29,'11-16','独立O读取器内容身份不一致','product_state','R3 R4',
     '内容摘要改为canonical grid/support/native states等，request/acquisition与内容身份分离；两个独立reader同内容应同digest。',
     '观测/请求身份混入内容身份，导致未变内容被误当新约束。',[],['341f0cc3c'])
case(30,'11-17','198项协作文档债务阻断全局门禁','coordination_debt','R2 R6',
     '118份文件198项命名/字段/章节/邮箱违规；当前诊断文档不在其内，global WF1仍失败。',
     '可执行规范未在记录产生时持续落实；全局历史噪声降低新缺陷的可定位性。',
     [E+'o_packing_diagnosis/20261117/contract_findings.json',D+'reviews/2026-11-17_1959_contract-findings-impact.md'],
     limit='文档检查失败不证明ROS故障；本轮不补造历史完成时间/版本来清零。')

roots = {
 'R1': '跨边界语义分叉，局部正确替代实际消费者正确',
 'R2': '判据不具判别力，缺失/空集/自证覆盖和私有入口绕过',
 'R3': '运行、输入、判定与证据内容身份没有完整绑定',
 'R4': '生命周期、并发、所有权与时间次序未显式覆盖',
 'R5': '失败时的真实输入和首个分歧没有及时固化',
 'R6': '测量与验收范围不闭合，局部结果外推整链/容量/性能',
}
source_rows = []
for row in rows:
    for rev in row['commits']:
        full = subprocess.check_output(['git','rev-parse',rev],text=True).strip()
        row.setdefault('exact_commits',[]).append(full)
        patch = BASE/'commits'/(rev+'.patch')
        if not patch.is_file(): raise RuntimeError(f'missing patch {rev}')
    for source in row['sources']:
        p=Path(source)
        if not p.is_file(): raise RuntimeError(f'missing primary record {source}')
        dst=BASE/'records'/p
        dst.parent.mkdir(parents=True,exist_ok=True)
        if not dst.exists(): shutil.copyfile(p,dst)
        h=hashlib.sha256(dst.read_bytes()).hexdigest()
        source_rows.append(dict(case=row['id'],path=source,snapshot=str(dst.relative_to(BASE)),sha256=h,bytes=dst.stat().st_size))
    row['preventions'] = [f'P{int(root[1:])}' for root in row['roots']]

result={'schema':'monthly-rework-cases-v1','unit':'manually reviewed case families, not exhaustive unique defect counts',
        'case_count':len(rows),'roots':roots,'cases':rows,
        'intentional_changes':[{'source':'docs/agents/discuss/2026-10-30_1727_occ-grid-acceptance-2cm-g7.md','change':'用户将分辨率目标1cm调整到2cm；不计作bug或失败回滚。'},
         {'commit':'0224e0abe0dd923bda718eadd7e9633ecc0e75e1','change':'用户确认chamfer-only且产品提交变化，单代全矩阵重新采集；不把合规重测计作无效返工。'}],
        'coverage_limits':['1181提交主题与1111文件名索引完成；344/441是检索线索，不是344/441个独立缺陷。','30个案例族做了来源复核；没有逐行审查一个月全部源代码、私有聊天或所有原始仿真数据。','历史测试通过数字来自同期记录；本轮只执行新工具离线验证，不给当前产品重新签字。']}
result['preventions'] = {
 'P1': {'root':'R1','owner':'producer/transport/consumer module owner','implemented_as':'normative rule and skill','path':'docs/architecture/validation.md','trigger':'interface repair or second repair of the same invariant','limit':'No new regression suite was added to every historical product module.'},
 'P2': {'root':'R2','owner':'runner/judge owner','implemented_as':'automated CLI control runner','path':'scripts/validation/gate_controls.py','trigger':'before freezing a changed acceptance tool','verification':'15 behavioral test methods and 3 retained synthetic controls of the existing A0 CLI','limit':'Only declared controls are qualified; product facts and full semantic coverage are not certified.'},
 'P3': {'root':'R3','owner':'build/runtime/judge owner','implemented_as':'existing production parity plus control-run file hashes and exclusive output','path':'scripts/production/README.md','trigger':'runtime changes, evidence reuse or rejudgment','limit':'Dependency completeness is declared by the caller; restored transient edits are not detectable.'},
 'P4': {'root':'R4','owner':'state/lifetime module owner','implemented_as':'behavioral boundary requirements in rule and skill','path':'docs/architecture/validation.md','trigger':'optimization or lifecycle change','limit':'No live concurrency, TF or resource experiment was run in this audit.'},
 'P5': {'root':'R5','owner':'collector/execution owner','implemented_as':'reuse existing failure evidence and capture-health rules','path':'.cursor/rules/debug-evidence.mdc','trigger':'before another failure reproduction','limit':'Missing historical inputs remain not_evaluated.'},
 'P6': {'root':'R6','owner':'task owner and reviewer','implemented_as':'scoped verdict, measurement and affected-scope retest rules','path':'docs/architecture/validation.md','trigger':'plan, report or rejudgment','limit':'Global document debt remains 198; no capacity, reliability or savings estimate.'},
}
(BASE/'cases.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
(BASE/'sources.json').write_text(json.dumps(source_rows,ensure_ascii=False,indent=2)+'\n')
print('case families',len(rows),'source snapshots',len(source_rows))
for k,v in roots.items():print(k,sum(k in row['roots'] for row in rows),v)
