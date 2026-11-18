"""Source-bound, manual purpose classification; no detector construction."""
import ast
from collections import Counter
import hashlib
import json
from pathlib import Path

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
path = ROOT/'src/luggage_perception/scripts/luggage_detector_node.py'
data = path.read_bytes()
tree = ast.parse(data)
cls = next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name == 'LuggageDetector')

GROUPS = {
 'configuration_and_policy': ('配置与策略参数', '''_world_frame _use_semantic _cloud_data_frame _voxel_size
 _estimate_retry_count _estimate_retry_period _suitcase_update_timeout _roi_margin _cloud_max_age
 _min_points _min_confidence _platform_z _support_mode _raw_buffer_maxlen _top_surface_mode
 _use_instance_mask _component_config _dynamic_config _publish_observed_suction_domain
 _support_wait_timeout _support_stride _frame_scene_revision'''),
 'algorithm_and_service_components': ('算法与业务服务组件', '''_view_wait _pipeline _suction_evaluator
 _geometry_gate _join _frame_window _directed_suction_service _frozen_suction_service _pickup_view_service'''),
 'acquisition_and_cached_data': ('采集、对齐队列与缓存数据', '''_latest_rgb _raw_buffer _instance_mask_buffer
 _pending_joins _ready_joins _estimates _support_intrinsics _support_gate_by_key _latest_cloud
 _latest_stamp _latest_frame _rgb_by_stamp _body_geometry_window _label_mask_buffer _last_suction_eval'''),
 'identity_and_authorization': ('当前身份、观测状态与授权关联', '''_status _filter_stats _box_epoch_seen
 _box_id _box_generation _auth_reads _last_selected_stamp _geometry_payload_attached _frame_seq'''),
 'ros_and_tf_handles': ('ROS 与 TF 句柄', '''_suction_top_domain_pub _directed_suction_ros_service
 _pickup_view_ros_service _diag_pub _stream_stats_pub _latest_pub _tf_buffer _tf_listener
 _frame_pub _detection_v2_pub _suction_v2_pub'''),
 'threading_and_synchronization': ('线程与同步', '''_group _scratch_lock _view_lock _join_emit_lock
 _estimate_thread _support_info_lock _raw_lock _frame_lock _cloud_lock'''),
 'diagnostics_and_capture': ('诊断计数、失败信息与证据采集', '''_timing _instance_mask_counts _raw_counts
 _last_raw_lookup _last_failure_reason _last_tf_error _last_plane_detail _last_cloud_stamp_sec
 _last_cloud_age_sec _last_warn_ns _last_support_diag _suction_input_capture
 _support_geometry_capture _support_failure_capture _frame_capture'''),
 'memory_maintenance': ('内存维护', '''_gc_on_epoch _gc_post_epoch_deadline _scratch_buffers'''),
}
owners = {}
for category, (label,names) in GROUPS.items():
    for name in names.split():
        if name in owners:raise ValueError('duplicate category: '+name)
        owners[name] = category

attributes = {}
methods = []
for method in cls.body:
    if not isinstance(method,(ast.FunctionDef,ast.AsyncFunctionDef)):continue
    methods.append(dict(name=method.name,line=method.lineno,
        if_statements=sum(isinstance(n,ast.If) for n in ast.walk(method)),
        conditional_expressions=sum(isinstance(n,ast.IfExp) for n in ast.walk(method))))
    for node in ast.walk(method):
        if (isinstance(node,ast.Attribute) and isinstance(node.ctx,ast.Store)
                and isinstance(node.value,ast.Name) and node.value.id == 'self'):
            row = attributes.setdefault(node.attr,dict(name=node.attr,first_assignment_line=node.lineno,
                assignment_lines=[],writing_methods=set()))
            row['assignment_lines'].append(node.lineno)
            row['writing_methods'].add(method.name)
assert set(attributes) == set(owners), dict(unclassified=sorted(set(attributes)-set(owners)),
                                        missing=sorted(set(owners)-set(attributes)))
for name,row in attributes.items():
    row.update(category=owners[name],category_label=GROUPS[owners[name]][0],
               writing_methods=sorted(row['writing_methods']),assignment_lines=sorted(row['assignment_lines']))
counts = Counter(row['category'] for row in attributes.values())
result = dict(path=str(path.relative_to(ROOT)),sha256=hashlib.sha256(data).hexdigest(),
    total_written_attribute_names=len(attributes), direct_methods=len(methods),
    if_statements=sum(r['if_statements'] for r in methods),
    conditional_expressions=sum(r['conditional_expressions'] for r in methods),
    direct_create_client_calls=sum(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)
        and n.func.attr == 'create_client' for n in ast.walk(cls)),
    categories=[dict(id=k,label=v[0],count=counts[k]) for k,v in GROUPS.items()],
    attributes=sorted(attributes.values(),key=lambda r:r['name']),methods=methods,
    limitations=['Manual primary-purpose groups, not proposed modules or immutable-state types.',
        'self attribute assignments only; container/nested-object mutation and dynamic setattr are not counted.',
        'Constructor-only assignment does not make the referenced object immutable.',
        '183 syntax if statements are not 183 state-machine gates, nor proof of redundant defensive code.',
        'Zero direct create_client calls says nothing about calls inside component implementations.',
        'Conditional/lazy attributes need not all exist simultaneously.'])
(OUT/'detector_attributes.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:result[k] for k in ['total_written_attribute_names','if_statements',
    'conditional_expressions','direct_create_client_calls','categories']},ensure_ascii=False,indent=2))
