"""Derive reviewed scope/findings and preserve the collected source bytes."""
from collections import Counter, defaultdict
import hashlib
import io
import json
from pathlib import Path
import tarfile

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
inventory = json.loads((OUT / 'inventory.json').read_text())


def write(name, value):
    (OUT / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def evidence(path, needle):
    data = (ROOT / path).read_bytes()
    lines = data.decode().splitlines()
    matches = [i + 1 for i, line in enumerate(lines) if needle in line]
    if not matches:
        raise ValueError((path, needle))
    return dict(path=path, line=matches[0], anchor=needle, sha256=sha(data))


P = 'src/luggage_planning/luggage_planning/'
findings = []


def finding(number, title, priority, mechanism, proposal, invariant, verification, refs):
    findings.append(dict(id=f'C{number:02}', title=title, priority=priority,
        basis='source_established; onboarding impact is an engineering inference',
        mechanism=mechanism, proposal=proposal, preserve=invariant,
        proposed_verification=dict(status='not_evaluated', procedure=verification),
        evidence=[evidence(path, needle) for path, needle in refs]))


finding(1, '默认路线说明与有效启动配置矛盾', 'P0',
    'README 仍称裸启动走 legacy_segments；launch 默认加载 joint_operation profile，CLI > profile > fallback。',
    '补一个人工入口导航；现有路线文档绑定有效 profile/解析清单，区分当前、兼容、评测入口。',
    '不改变默认参数；不把 legacy fallback 当作 effective default。',
    '用现有 profile resolver/launch 测试验证裸启动、空 profile、显式 CLI 三种输入；文档表与解析输出逐项一致。',
    [('src/luggage_planning/README.md', 'bare simulation launch'),
     ('src/luggage_gazebo/launch/sim_world.launch.py', "'config', 'joint_operation.profile.yaml'"),
     ('src/luggage_gazebo/config/joint_operation.profile.yaml', 'planning_pipeline: joint_operation'),
     ('src/luggage_description/luggage_description/runtime_profile.py', 'def resolve_profile')])
finding(2, '高度兼容命名与过期注释叠加', 'P0',
    'inner_dimensions 历史返回 upper-Z；当前 solver 注释仍说 oracle inner_size[2] 是 ceiling，而 v4 已分离尺寸和坐标。',
    '先纠正近端注释；新消费者使用现成 usable_dimensions/ceiling getter，旧 getter 标为兼容接口。',
    '保留 1.48 高度、2.01 ceiling、活动场景变换及 v3 归档解释；不改 wire 数值。',
    '活动部署及非默认研究场景分别检查尺寸/绝对坐标；v3/v4 归档重判保持原结果，新调用不得用旧 getter 取高度。',
    [('src/luggage_packing/scripts/placement_planner_node.py', 'DIFFERENT convention from the oracle pair'),
     ('src/luggage_description/luggage_description/scene_tf_config_utils.py', 'def container_inner_dimensions'),
     ('src/luggage_description/luggage_description/scene_tf_config_utils.py', 'def container_usable_dimensions'),
     ('scripts/occ_compat/v1_states.py', 'def _k01_hull')])
finding(3, '感知节点承担多种状态生命周期', 'P1',
    '检测节点同时管理输入关联、线程、重试、几何/支撑、服务与证据；理解一个回调需要理解大量共享属性。',
    '按采集关联/session、检测应用流程、证据输出拆边界，ROS node 只装配适配器；复用现有算法模块。',
    '保留 acquisition stamp/frame/identity、单一状态写入者、撤销及 worker 停止语义。',
    '离线回放乱序、过期、缺帧、reset/revocation、重试成功和失败、shutdown；输出内容与身份绑定和拆分前一致。',
    [('src/luggage_perception/scripts/luggage_detector_node.py', 'class LuggageDetector'),
     ('src/luggage_perception/scripts/luggage_detector_node.py', 'def _pop_raw_world_with_retry'),
     ('src/luggage_perception/scripts/luggage_detector_node.py', 'def _capture_store')])
finding(4, '运行端口混合长期依赖与单次操作状态', 'P1',
    'RuntimePorts 同时保存模型/clients 和 plan/map/ownership flags；view 通过 parent/base 访问宿主内部并修改共享 rpc.cancelled。',
    '区分冻结配置、长期端口和 ActiveOperation；view 显式接收最小能力接口，不传整个 runtime。',
    '同一 MotionOwnership、取消时吸附保持、持久 journal、防重复执行与 native 再认证不变。',
    '行为覆盖正常/取消/旧回调/重启/持物不确定/视角失败；独立构造 view 适配器，无完整宿主也能验证；执行权限仅原 owner 可发放。',
    [(P+'joint_operation/runtime_ports.py', 'class OperationRuntimePorts'),
     (P+'joint_operation/runtime_ports.py', 'self.plan = self.message'),
     (P+'joint_operation/runtime.py', 'self.node,self.owner=node,node._motion_owner'),
     (P+'joint_operation/view_execution_ports.py', 'self.base.rpc.cancelled=cancelled')])
finding(5, '核心类型命名空间和别名掩盖真实所有者', 'P2',
    '全链共用 Snapshot/Transform 放在 placement_prior；NativeViewCertificationPort 实际是单路径认证器别名。',
    '明确 PlanningSnapshot/RigidTransform 的真实语义和归属；迁移时保留 re-export/对象身份；标明别名无新增能力。',
    'MapSnapshot 与完整规划场景不是同一个类型；现有低层依赖方向和历史导入契约保留。',
    '现有消费者导入、对象身份、序列化与 source/install 模块布局检查通过；分批迁移，不一次全仓重命名。',
    [(P+'placement_prior/contracts.py', 'class Snapshot'),
     (P+'placement_prior/contracts.py', 'class Transform'),
     (P+'joint_operation/view_certification.py', 'NativeViewCertificationPort ='),
     (P+'joint_operation/map_source.py', 'luggage_mapping.source')])
finding(6, '独立 placement 服务兼容适配和业务准入交织', 'P2',
    '同一节点拥有 v1/v2 输入、坐标变换、map admissibility、有效性和提交 ledger、求解及诊断；不是所有当前流程都经过该节点。',
    '先把 v1 wire 适配隔离，再提取 admitted-input 到求解结果的接口；有效性/commit ledger 仍单一所有者。',
    '未核实消费者前不删 v1；fresh lease、未知/支撑门限及实际共享 placement_query 不变。',
    'v1/v2 各自请求归一化、stale lease 拒绝、commit/replay 行为一致；complete-operation 直接调用共享内核保持一致。',
    [('src/luggage_packing/scripts/placement_planner_node.py', 'def _handle_v2'),
     ('src/luggage_packing/scripts/placement_planner_node.py', 'def _handle(self'),
     (P+'placement_prior/requests.py', 'from luggage_packing.placement_query import placement_query'),
     (P+'joint_operation/prepare_node.py', 'pool = enumerate_placements')])
finding(7, '工具拆文件后仍依赖隐式宿主对象', 'P2',
    'OperationPickup 把整个 host 传入，读 clients、images、launch、folder，并写 capture 计数与 active 状态；边界不能独立理解。',
    '显式传入 RPC/record/map/evidence 能力及受管 capture session；旧大型 driver 的共享纯 helper 逐项抽离。',
    '三项仍有消费者的 Gazebo driver 不退役；原 evidence 格式、deadline、重试和 capture 所有权保留。',
    '用最小假端口构造 pickup；成功/失败保存相同关联证据；老工具消费者 smoke/import 和退出契约通过。',
    [('src/luggage_gazebo/luggage_gazebo/operation_pickup.py', 'self.host = host'),
     ('src/luggage_gazebo/luggage_gazebo/operation_pickup.py', 'host.pickup_capture_count += 1'),
     ('src/luggage_gazebo/scripts/place_smoke_driver.py', 'class PlaceSmokeDriver')])
finding(8, '同名内容比较函数比较的对象和语义不同', 'P1',
    'source.same_planning_content 比 provenance 子集（含 map_revision）；snapshot.same_planning_content 比 native volume/surface 内容（排除 provenance）。',
    '使用能表达 source identity 与 native collision content 的不同名称；补字段 producer/change/invalidation/frame 表。',
    '不合并 observed_revision、map_revision、validity_generation；比较策略、年龄及单独 freshness 检查保持不变。',
    '相同 native 内容但观察/融合版本变化、epoch/config/generation 改变、陈旧时间分别验证；两个比较函数保持原 truth table。',
    [('src/luggage_mapping/luggage_mapping/source.py', 'def same_planning_content'),
     ('src/luggage_mapping/luggage_mapping/snapshot.py', 'def same_planning_content'),
     ('src/luggage_mapping/luggage_mapping/snapshot.py', 'class SnapshotPort')])
finding(9, '配置读取分散，名称和生效层级需要跨文件推导', 'P1',
    'launch 的 occupancy_backend 转为端口 map_backend；prepare/runtime 分别读取同类 geometry policy，默认值、profile 与 CLI 均需核对。',
    '复用 resolved launch manifest，按物理契约/搜索预算/观测策略列单位、覆盖链、owner、freeze 时机；同类构造用窄配置记录。',
    '不合并不同性质的 tolerance、不引入新间隙/预算，不把全仓配置集中到一个 god config。',
    '现有 sim RGB-D、显式覆盖、硬件 profile 分别产生解析清单；同名物理策略在准备/执行两侧一致，预期差异显式标注。',
    [('src/luggage_gazebo/launch/sim_world.launch.py', "profile_arg('occupancy_backend'"),
     (P+'joint_operation/runtime_ports.py', "self.map_backend = str(param('map_backend'"),
     (P+'joint_operation/prepare_node.py', 'collision_margin_m'),
     ('src/luggage_gazebo/luggage_gazebo/operation_launch.py', 'resolved')])
finding(10, '组件/实机文档混合初始阶段说明与当前职责', 'P0',
    'observer 开头仍称无 lease logic，下文却说明 SnapshotRepository；导出命令引用当前已缺失 scene_tf.yaml；实机 README 的主机环境陈述没有现场范围。',
    '区分后端不拥有执行授权与拥有快照 lease；示例引用现行场景来源；实机文档声明适用主机/ROS/profile。',
    'ROS1 Noetic 实机通道不可因仿真 ROS1 退役而一并删除；不猜测现场硬件是否仍使用。',
    '离线解析文档命令的输入路径和 profile，所有列出的文件存在；硬件现场可运行性保持 not_evaluated，待现场独立验收。',
    [('src/uld_occ_observer/README.md', 'run lease logic'),
     ('src/uld_occ_observer/README.md', 'SnapshotRepository'),
     ('src/uld_occ_observer/README.md', '--scene-config src/luggage_description/config/scene_tf.yaml'),
     ('deployment_ws/README.md', 'This host currently has')])

generated = 'src/luggage_planning/data/reachability_ikfast/ikfast_transform6d.cpp'


def classification(row):
    if row['path'] == generated:
        return 'generated_ikfast'
    if row['package'] == 'pymoveit2':
        return 'external_dependency_pymoveit2'
    return 'workspace_owned'


counts = Counter()
lines = Counter()
for row in inventory['files']:
    key = ':'.join((classification(row), row['kind'], row['suffix']))
    counts[key] += 1
    lines[key] += row['lines']
adj = defaultdict(set)
for src, dst in inventory['static_import_edges']:
    adj[src].add(dst)
by_path = {r['path']: r for r in inventory['files']}
closures = []
for start in [P+'joint_operation/prepare_node.py',
              'src/luggage_planning/scripts/motion_planner_node.py',
              'src/luggage_perception/scripts/luggage_detector_node.py']:
    seen, pending = set(), [start]
    while pending:
        node = pending.pop()
        if node not in seen:
            seen.add(node)
            pending.extend(adj[node]-seen)
    closures.append(dict(entry=start, files_including_entry=len(seen),
                         lines=sum(by_path[n]['lines'] for n in seen)))
analysis = dict(raw_files=len(inventory['files']), packages=len(inventory['packages']),
    counts=dict(sorted(counts.items())), lines=dict(sorted(lines.items())),
    corrections=['Raw inventory limitation says generated/vendor excluded too broadly. '
        'The directory filter skipped src/vendor, but included one explicitly generated IKFast source '
        'and the first-class external dependency package pymoveit2. Use these derived classifications.'],
    static_import_closures=closures,
    caution='Import closures include conditional/compatibility imports; not execution traces or required reading lists.',
    absent_paths={p:not (ROOT/p).exists() for p in ['README.md',
        'src/luggage_perception/README.md', 'src/luggage_description/config/scene_tf.yaml']},
    human_onboarding=dict(status='not_evaluated', reason='No unfamiliar engineer timed on representative tasks.'),
    runtime_behaviour=dict(status='not_evaluated', reason='Read-only source audit; no simulator/hardware execution.'))
write('analysis.json', analysis)
write('findings.json', findings)

# Archive every census source plus the reviewed manual pointers. This captures
# pre-existing dirty input bytes, without treating them as this audit's changes.
expected = {r['path']:r['sha256'] for r in inventory['files']}
expected.update({r['path']+'/package.xml':r['manifest_sha256'] for r in inventory['packages']})
expected.update({r['path']:r['sha256'] for f in findings for r in f['evidence']})
extras = ['docs/CONTEXT.md', 'docs/README.md', 'docs/architecture/README.md',
    'docs/architecture/production_orchestration.md',
    'src/luggage_planning/luggage_planning/standalone/context.py',
    'src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py',
    'scripts/production/run.sh', 'scripts/production/build.py']
for path in extras:
    expected[path] = sha((ROOT/path).read_bytes())
drift = [p for p,h in expected.items() if sha((ROOT/p).read_bytes()) != h]
if drift:
    write('source_drift.json', drift)
    raise SystemExit('Source drift; do not overwrite frozen collection: '+str(drift))
archive = OUT/'sources.tar.gz'
if archive.exists():
    raise SystemExit('Source archive exists; preserve first snapshot')
with tarfile.open(archive, 'w:gz') as tar:
    for path in sorted(expected):
        data = (ROOT/path).read_bytes()
        info = tarfile.TarInfo(path)
        info.size = len(data)
        info.mode = 0o644
        info.mtime = 0
        tar.addfile(info, io.BytesIO(data))
write('source_manifest.json', dict(files=expected, archive=archive.name,
    archive_sha256=sha(archive.read_bytes()), source_drift=drift))
print(json.dumps(dict(raw_files=analysis['raw_files'], packages=analysis['packages'],
    findings=len(findings), archived_files=len(expected), archive_bytes=archive.stat().st_size,
    source_drift=drift, static_import_closures=closures), ensure_ascii=False, indent=2))
