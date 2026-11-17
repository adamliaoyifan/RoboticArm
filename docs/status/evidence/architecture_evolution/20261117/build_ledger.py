#!/usr/bin/env python3
"""Encode reviewed cases; classifications are analyst judgments, not scan verdicts."""
import json
import subprocess
from collections import Counter
from collect import OUT, ROOT, BASE

CASES = []


def case(id, title, classification, purpose, origins, changes, observation,
         problem_status, decision, scope, protected, profiles, proofs, paths, prevention):
    def revision(value):
        return subprocess.check_output(["git", "rev-parse", value + "^{commit}"], cwd=ROOT, text=True).strip()
    CASES.append(dict(
        id=id, title=title, classification=classification,
        historical_purpose=purpose, origin_commits=[revision(x) for x in origins],
        evolution_commits=[revision(x) for x in changes],
        current_observation=observation, original_problem_status=problem_status,
        disposition=decision, proposed_removal_scope=scope, protected_scope=protected,
        required_verification_profiles=profiles, proof_probes=proofs,
        source_paths=paths, prevention=prevention,
        runtime_removal_verified=False, scope_revision=BASE,
        confidence='source_established; operational safety after removal not_evaluated'))


def main():
    case('A01','整链 Prepare/Execute 和单一动作 owner','intentional_active',
         '把抓前选择、载箱、释放、退出绑定为同一计划，避免抓后另算放置和认证A执行B。',
         ['6c0cd41d','911e03d4'],['299bd2b6','eab69ea0'],
         '默认装箱入口走整链；独立抓取和只读诊断分别有明确入口，legacy+joint 混用先拒绝。',
         '问题仍可能发生，屏障正在防止它；非过期 workaround。','retain',None,
         '动作互斥、事件屏障、实际附件和地图重认证全部保留。',[],
         ['diff-6c0cd41d35','diff-911e03d4f6','diff-299bd2b67a','extra-source-17','source-14'],
         ['src/luggage_planning/scripts/motion_planner_node.py','src/luggage_planning/launch/hardware_packing.launch.py'],
         '判断入口退役以实际注册/消费者为准；服务定义存在不等于正在执行。')
    case('A02','共享地图读取及显式 O/G owner','intentional_active',
         '避免多个模块各自拼图、重采样或读取不同版本；明确地图唯一写入方和证据来源。',
         ['17859a72'],['ea19c48c','4948368c','341f0cc3'],
         '旧G事务owner与O lease不是简单重复；luggage_mapping给出共享snapshot边界，producer与epoch仍有不同语义。',
         '一致性/生命周期问题未消失；不能据O当前优先就删G核心或双后端身份。','retain',None,
         '保持原生分辨率、初始化来源、未知状态及唯一owner。',[],
         ['diff-17859a7286','diff-ea19c48c6f','boundary-source-mapping-snapshot','boundary-source-mapping-observer','source-29'],
         ['src/luggage_mapping/luggage_mapping/snapshot.py','src/luggage_mapping/luggage_mapping/observer.py'],
         '共享的是证据边界，不是抹掉后端差异；删除前核对producer到最终admission。')
    case('A03','严格帧契约和底层统一 AttachmentGeometry','intentional_active',
         '隔离v1/v2迁移，消除坐标/尺寸混用和packing/planning重复包络实现。',
         ['7af40220','4f8801bb'],['a32800a6','cffc2c23'],
         '当前几何实现在description；planning旧路径重导出同一类型。薄重导出不同于第二套几何算法。',
         '原语义错误可复发；统一核心仍必要。','retain',None,
         '底层bindings、几何类身份、冻结/digest/异常语义；不顺手删兼容导出。',[],
         ['diff-7af40220c9','diff-4f8801bb07','extra-diff-a32800a6','diff-cffc2c23f5','extra-source-00','extra-source-01'],
         ['src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py','src/luggage_planning/luggage_planning/planning_contract/attachment_geometry.py'],
         '把重复实现和兼容导出分开审查，不能按文件名相似删除。')
    case('A04','内容身份与观测身份分离、约束变弱时复用证明','intentional_active',
         '相同地图重复观测不应无条件废弃计划，也不能借新时间戳刷新旧证据；复用仍需包含关系证明。',
         ['493a454c'],['341f0cc3'],
         '当前内容digest与请求/观测时间分离；约束复用要求当前blocked volume包含于已检查体积。',
         '是带条件的优化设计，实际收益和长期命中率未在本轮测量。','retain',None,
         '初始化、epoch、配置、有效代及UNKNOWN语义，不以时间相近替代一致性。',[],
         ['diff-493a454c65','diff-341f0cc3c3','source-26'],
         ['src/luggage_mapping/luggage_mapping/constraint_reuse.py'],
         '声明实现与声明收益分开；保留拒绝和生命周期边界测试。')
    case('A05','当前URDF自遮挡与时间戳TF等待','intentional_active',
         '观测O前剔除机器人和确认载箱回波，避免把自身当静态障碍。',
         ['9ea2c453'],['5dcf60bc'],
         'C++ observer_self_mask以URDF ShapeMask处理；后续有严格采集时刻TF队列，不走旧Python latest fallback。',
         '自遮挡和时间对齐需求仍在。','retain',None,
         '保留实际URDF过滤、采集时刻TF、失效拒绝和当前mask服务。',[],
         ['extra-diff-9ea2c453','extra-diff-5dcf60bc','extra-source-09','extra-source-10'],
         ['src/luggage_perception/src/observer_self_mask_node.cpp','src/luggage_perception/scripts/observer_depth_node.py'],
         '旧自滤模块退役不等于取消当前自遮挡能力。')
    case('A06','Depth-primary不等于语义识别和Livox都过期','intentional_active',
         '深度提供测量几何，语义/实例区域参与抓取关联；LiDAR有独立结构/时间语义。',
         ['7bd6ac8e'],['12a7998d'],
         '预处理和语义节点仍安装；当前detector/语义流水线有消费者。旧YOLO路线归档不代表semantic_segmenter/CLIP可删除。',
         '数据生产职责仍在；本轮不重新验收传感器。','retain',None,
         '当前实测实例/支持区域、独立LiDAR输入与设备配置。',[],
         ['diff-7bd6ac8e50','extra-diff-12a7998d','source-19','source-30','final-source-preprocessor','final-source-semantic'],
         ['src/luggage_perception/luggage_perception/semantic_segmenter.py','src/luggage_perception/luggage_perception/sensor_preprocessor.py'],
         '按具体消费者而非历史路线标签判断能力是否过期。')
    case('D01','place_service._copy_segments','obsolete_helper',
         'v2转world TCP时期把纯段复制成旧MotionSegment消息。',
         ['904a6de2'],['9e45b00a'],
         '当前源码只有定义，无符号引用；后续真实输出走_route_motion_messages/_route_carry_segments。20行函数体。',
         '旧复制路径已被替代。','remove_function_candidate',
         '仅删除_copy_segments及经AST确认随之无用的import。',
         '整个place_service、handle_build_v2与当前route消息编码不能删除。',['V1'],
         ['source-05','diff-904a6de24b','diff-9e45b00aaf','refs-research-semantics'],
         ['src/luggage_planning/luggage_planning/place/place_service.py'],
         '替换生产输出时同步清理原private helper。')
    case('D02','place_service._build_motion_messages','obsolete_helper',
         '早期typed生成段的F15消息编码，保留目标、waypoint和策略字段。',
         ['b6b6336f'],['9e45b00a','299bd2b6'],
         '当前模块零调用；test_st09_typed_build仅import此名字，没有使用它。实际测试仍覆盖timed joint legs。28行函数体。',
         '旧编码路径已由timed/native及isolated-pick路径替代。','remove_function_candidate',
         '删除此函数和该测试文件中的单个未使用import。',
         '不删除现有typed输出/序列化测试，不删除其他pose编码和默认named refusal。',['V1'],
         ['source-05','extra-source-19','extra-diff-b6b6336f','diff-9e45b00aaf'],
         ['src/luggage_planning/luggage_planning/place/place_service.py','src/luggage_planning/test/test_st09_typed_build.py'],
         '测试导入不等于行为消费；先看实际断言对象。')
    case('D03','fixed_tool_vertices及_mesh_path','obsolete_helper',
         '从MoveIt同源URDF提取固定工具保守顶点，为舱口投影预筛。',
         ['ba3a1cde'],['27248965'],
         '11月13日显式移除prepare_node和native测试调用，改为payload截面+完整模型原生碰撞。当前fixed_tool_vertices仅定义。两函数57行。',
         '已证实整头投影会误要求仍在舱外的相机等完全进入，原预筛被撤销。','remove_function_candidate',
         '可先删除两个无消费者函数及私有依赖；模块文件暂保留明确的退役stub。',
         'python_module_layout把此文件列为替换目标，直接删文件会令现有build/check_install拒绝；完整模型碰撞和payload开口路由保留。',['V2'],
         ['source-08','diff-ba3a1cde79','diff-27248965e9','extra-source-04','extra-source-05'],
         ['src/luggage_planning/luggage_planning/joint_operation/aperture_tool_geometry.py','src/luggage_planning/luggage_planning/joint_operation/aperture.py'],
         '撤销一项设计时同时核对生产调用、测试和部署迁移元数据。')
    case('D04','planning.adapters.frame_message_adapters上层包装','migration_debt',
         'ST01迁移的opt-in包装，为旧消费者隔离v2 profile和边界诊断。',
         ['4f8801bb'],['b96a0d23'],
         '当前仅planning和packing迁移测试直接导入；底层description bindings仍活跃。',
         '上层隔离层已无静态生产消费者；诊断错误路径等价尚未验证。','archive_after_test_retarget',
         '将测试等价地落到底层入口后归档该planning包装。',
         'perception同名frame_message_adapters有真实节点消费者，不属于本候选。',['V3'],
         ['source-07','diff-4f8801bb07','refs-module-boundaries','final-source-packing-frame-test'],
         ['src/luggage_planning/luggage_planning/adapters/frame_message_adapters.py'],
         '迁移包装记录最后消费者和退出条件，保留错误诊断而非保留无用层级。')
    case('D05','routing.retreat_continuation','unadopted_algorithm',
         '避免长退避总角差被短步branch门限误拒；用有界小步IK连续种子提案。',
         ['437d9eaa'],['e9e7cb9e'],
         '仅专属测试调用；未发现当前生产整链接入。',
         '长退避问题是否仍存在 not_evaluated；不能把算法未接入说成需求消失。','archive_candidate',
         '算法及专属测试可移研究/历史区，保留可重放入口。',
         '不修改当前退避、branch门限、步长或native认证。',['V4'],
         ['source-02','diff-437d9eaaac','refs-module-boundaries'],
         ['src/luggage_planning/luggage_planning/routing/retreat_continuation.py'],
         '区分实现完成、生产接入和实验收益。')
    case('D06','capture.ik_diagnostics','legacy_experiment',
         '输出EXPLORE_IK_EVENT稳定单行JSON；初始快照已含实现，首次设计讨论不可恢复。',
         ['abdf8811'],['b96a0d23'],
         '仅test_ik_diagnostics调用，无当前实验/节点输出调用。',
         '最初场景是否仍需该格式 not_evaluated。','archive_candidate',
         'formatter及专属测试一起归档，保留历史日志前缀说明。',
         '不删当前native诊断/capture模块。',['V4'],
         ['source-06','history-06','refs-module-boundaries'],
         ['src/luggage_planning/luggage_planning/capture/ik_diagnostics.py'],
         '对初始导入代码不虚构动机；实验结束时声明输出消费者。')
    case('D07','旧Python RobotSelfPointFilter','migration_debt',
         'ROS1世界点云/运动门控relay按每link TF移除机器人；容忍缺TF时尝试latest。',
         ['abdf8811'],['9ea2c453','5dcf60bc'],
         'HEAD消费者为两个非安装ROS1 reference节点及专属测试；当前O用C++同源URDF、采集时刻TF mask。',
         '旧消费者在工作区归档；不能把rospy迁移成新fallback来修已不用的链。','archive_after_ros1_retirement',
         '旧过滤器+专属测试与ROS1参考归档一起闭合，并更新旧deviation行。',
         '保持observer_self_mask与其TF/载箱边界；外部消费者和干净安装验证仍缺。',['V5'],
         ['source-23','refs-old-self-filter','source-19','extra-source-10','extra-diff-9ea2c453'],
         ['src/luggage_perception/luggage_perception/robot_self_point_filter.py'],
         '先问旧节点是否还运行，再决定修复旧模块还是退役。')
    case('D08','SIM-R1 reducer原型','unadopted_prototype',
         '提前用纯state/effect模型表达START授权、失败恢复、探索和request关联。',
         ['e40df980','713cfbb6'],['6c0cd41d','299bd2b6'],
         'HEAD只有专属fixture导入两个contract模块；Effect用IDL字符串，不创建真实ROS调用；dirty overlay已删除。',
         '原型没有成为当前执行适配器，需求由现行整链边界承担。','already_removed_in_worktree_not_head',
         '沿既有清理变更验收/提交，不重复删除；保留历史state/effect证据。',
         '现行START授权、request关联、失败恢复与suction_retry_contracts不属于可删除范围。',['V6'],
         ['source-00','source-01','diff-e40df9801d','refs-prototypes','worktree-overlay'],
         ['src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py','src/luggage_planning/luggage_planning/contracts/exploration_contracts.py'],
         '原型的测试通过不等于执行器已接入；终止原型时退役其专属fixture。')
    case('D09','已在dirty overlay退役的12个IDL','migration_debt',
         '早期ROS1检查/slot工具和SIM-R1意图接口，另含从未接入的服务定义。',
         ['abdf8811','e40df980'],['299bd2b6'],
         'HEAD129个IDL；12个在当前工作区缺失。当前prefix未找到这12个生成Python文件，备份prefix各有一份；未检查进程已加载类型和typesupport。',
         '已有并行清理成果，不能当作新发现的12个未修问题。','already_removed_in_worktree_not_head',
         '复用原清理记录、独立构建/CDR/符号证据；提交前重新确认对应最终源码。',
         '不把IDL无消费者推广成所有v1类型可删；不声称运行端点已消失。',['V6'],
         ['source-18','refs-prototypes','worktree-overlay'],
         ['src/luggage_msgs/CMakeLists.txt'],
         '区分生成声明、Python导出、动态符号、已加载进程和端点注册。')
    case('D10','v1 BuildMotionSequence/SelectPlacePath及旧工具','compatibility_bundle',
         '旧分段装箱和历史仿真/探针wire。',
         ['904a6de2'],['9e45b00a','299bd2b6'],
         '默认栈不注册旧Build/Select；至少5个旧工具仍引用，3个Gazebo工具仍在install(PROGRAMS)。',
         '生产路径已换；工具消费者没有一起退役。','blocked_by_remaining_consumers',
         '先将旧工具按用途归档或迁V2，再删除相应IDL/测试导入/安装声明，作为同一批。',
         '保留V2 Build/Select只读与独立抓取职责；冻结G fixture单列。',['V6'],
         ['diff-299bd2b67a','refs-legacy-entry','source-20'],
         ['src/luggage_msgs/srv/BuildMotionSequence.srv','src/luggage_msgs/srv/SelectPlacePath.srv','src/luggage_gazebo/CMakeLists.txt'],
         '禁止仅删除服务定义而遗留仍被安装的旧client。')
    case('D11','legacy RouteProducer factory及180秒诊断覆写','compatibility_bundle',
         '让旧Select的诊断预算真正到搜索器，区分于客户端等待；默认仍是冻结n*60s。',
         ['07beb458','a7a47551'],['eab69ea0'],
         'trajectory_selector兼容handler仍调用factory；源码注释production已落后于O默认实际入口。',
         '旧诊断场景不在默认生产，但冻结G/历史replay仍有用途。','blocked_by_remaining_consumers',
         '随旧selector整组隔离，先更正职责命名；不要单独删budget参数。',
         '不得将180秒套用到当前整链；不得放松冻结G或默认预算。',['V6'],
         ['source-04','source-14','diff-a7a475510d','refs-legacy-entry'],
         ['src/luggage_planning/luggage_planning/routing/factory.py'],
         '诊断覆写要绑定profile；迁移后审查production命名是否仍属实。')
    case('D12','corridor_supergraph硬编码历史场景','historical_fixture',
         '围绕冻结第二箱slot656及诊断移位重建走廊，不是线上RouteProducer。',
         ['07beb458'],['b96a0d23'],
         '有独立CLI；WORLD_T、APERTURE和/tmp路径属于旧dump场景。另有module_layout清理映射。',
         '旧诊断输入仍有历史重放价值；硬编码不证明当前部署正在用错TF。','archive_candidate_with_replay_contract',
         '归档为自带场景/输入身份的历史重放工具，或参数化旧输入；保留原默认快照。',
         '不能直接把WORLD_T改成当前部署值后复用旧结果；先处理module_layout目标约束。',['V4','V6'],
         ['source-03','history-03','refs-module-boundaries','extra-source-04','extra-source-05'],
         ['src/luggage_planning/luggage_planning/routing/corridor_supergraph.py'],
         '场景常量绑定fixture身份，避免把历史实验工具当生产可用工具。')
    case('D13','atlas.layout和value_estimator rollout','research_not_runtime',
         '前者研究底座停点覆盖并集；后者从未来尺寸分布抽样做rollout/CEM。初始快照已含。',
         ['abdf8811'],['e9e7cb9e'],
         'layout为离线测试；value_estimator由packing_replay真实调用，不能说无消费者。都非当前仅看实测来箱的生产决策。',
         '研究目标与当前产品约束不同，不等于算法错误或问题已不存在。','isolate_research_keep_replay',
         '从生产安装职责移到明确research/replay边界时保留算法、seed和数据；不是本轮直接删除项。',
         '不把未来箱库或研究UPPER-PRIOR接入当前生产；layout目标受module_layout约束。',['V4'],
         ['source-10','source-21','source-22','refs-research-semantics','extra-source-04'],
         ['src/luggage_planning/luggage_planning/atlas/layout.py','src/luggage_packing/luggage_packing/value_estimator.py','src/luggage_packing/luggage_packing/packing_replay.py'],
         '研究保留入口和复现实验身份；不凭文件仍在生产包就宣称已生效。')
    case('D14','v3 oracle高度shim及legacy尺寸API','compatibility_required',
         'schema v4修正inner_size携带绝对ceiling的问题，同时保留旧v3归档重判语义。',
         ['a32800a6'],[],
         'oracle注释明确shim目的；container_inner_dimensions仍被多个源码消费者调用并历史返回upper-Z。',
         '新producer错误已修；旧档消费问题仍存在，两个层次不能混为一谈。','retain_until_archived_judge_is_versioned',
         '可在独立版本历史judge完整冻结后缩小线上兼容范围；不能直接删fallback或重定义旧API返回值。',
         'floor/ceiling为坐标、inner_size为尺寸；历史结果原字节不变。',[],
         ['extra-source-08','extra-diff-a32800a6','source-13','refs-height-boundaries'],
         ['scripts/occ_compat/oracle.py','src/luggage_description/luggage_description/scene_tf_config_utils.py'],
         '修producer与删reader shim分开；以历史payload集合证明兼容边界。')
    case('D15','旧scene配置和legacy aperture fallback','migration_debt',
         '多个开发/仿真/部署profile及未显式四角的旧开口描述兼容。',
         ['abdf8811','7af40220'],['12a7998d'],
         'HEAD默认loader/launch仍引用scene_tf.yaml.example，旧opening宽高fallback仍实现；工作区已修改多入口并删除旧配置。',
         '默认scene迁移在进行；旧文件在HEAD不是无引用死文件。','blocked_by_inflight_configuration_migration',
         '完成所有默认参数/launch/test/安装资产切换并提交同一代配置迁移后再判定删除范围。',
         '保持active scene TF；fixture使用自己的scene，不替换历史坐标。',['V7'],
         ['source-13','extra-source-12','extra-source-13','extra-source-14','worktree-overlay'],
         ['src/luggage_description/luggage_description/scene_tf_config_utils.py','src/luggage_description/config/scene_tf.yaml.example'],
         '配置删除应是所有默认消费者的迁移，不能只对正文rg。')
    case('D16','python_module_layout及旧安装清除逻辑','intentional_migration_guard',
         '11月模块搬迁后防止colcon旧文件残留；不是运行时别名import hook。',
         ['b96a0d23'],[],
         'build使用prune，check_install读取映射；每个新目标源码/安装文件必须存在才允许清旧。',
         '增量安装会留旧文件的问题没有消失。','retain',None,
         '删除目标模块需先设计退休tombstone或明确stub；不能直接删映射解除检查。',[],
         ['diff-b96a0d230b','extra-source-04','extra-source-05','extra-source-06'],
         ['scripts/production/module_layout.py','src/luggage_planning/config/python_module_layout.json'],
         '无运行调用的元数据仍可承担部署防护职责。')
    case('D17','Architecture known deviations与旧源码模式断言','stale_documentation_or_judge',
         '迁移时期保留偏差清单；PF-A1用旧几何解析器名识别仿真特权输入位置。',
         ['abdf8811'],['b96a0d23'],
         'HEAD仍写无production IntegrateCargoView、legacy cartesian等历史偏差；PF断言要求旧函数名。部分对legacy成立，不能概括当前整链。dirty已修PF断言。',
         '问题表述/判别方式过期，不能据此宣称全部历史RS缺陷已经修复。','scope_or_retire_after_behavioral_evidence',
         '将偏差行绑定profile/consumer/版本；旧函数名断言由真正权限边界行为控制替代，复用已有修复不重复改。',
         '保留特权输入隔离、未知拒绝与实测commit要求；不为清表删除失败证据。',['V8'],
         ['source-34','source-24','extra-source-24','extra-source-25','worktree-overlay'],
         ['docs/architecture/README.md','src/luggage_perception/luggage_perception/eval/pf_a1_static_audit.py'],
         '偏差清单不是永久当前调用链；测试应约束行为而非旧实现拼写。')
    case('D18','碰撞padding、包络growth、release gap','frozen_policy_not_dead_code',
         '为测量误差/空间准入设置保守边界；有些padding曾未标定，但现行profile明确保留。',
         ['99989272'],['cffc2c23'],
         '硬件与仿真有不同明确profile数值；共享几何消除实现重复不意味着余量自动重复或可全部减去。',
         '各余量定量必要性本轮not_evaluated，用户当前要求冻结。','retain_pending_measurement',None,
         '不改变现有gap、growth、padding、support阈值；需按具体坐标/消费者实测后单独评审。',[],
         ['diff-999892720f','diff-cffc2c23f5','extra-source-07','source-26'],
         ['scripts/production/README.md','docs/architecture/production_orchestration.md'],
         '历史引入原因未量化不等于可以安全删除；先做误拒/漏拒对照。')
    profiles = {
        'V1': dict(scope='两个私有旧编码函数', commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_planning/test/test_st09_typed_build.py src/luggage_planning/test/test_frame_migration_selector.py src/luggage_planning/test/test_typed_candidate_pick.py src/luggage_planning/test/test_suction_candidate_planning.py src/luggage_planning/test/test_isolated_pick_phases.py'],
            expected='全部收集case各一次通过，零跳过；保持typed身份、真实CDR、拒绝place fallback、独立抓取阶段。'),
        'V2': dict(scope='旧整头投影函数，保留模块stub',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_planning/test/test_aperture_routing.py src/luggage_planning/test/test_module_layout_paths.py',
            'python3 -m unittest discover -s scripts/production -p test_module_layout.py -v'],
            expected='全部case各一次通过；payload可过/整头投影为空的反例仍被接纳为提案，完整模型碰撞不改。完整删除模块文件不在此profile授权范围。'),
        'V3': dict(scope='迁移上层wrapper到真正bindings边界',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_planning/test/test_frame_migration_messages.py src/luggage_packing/test/test_frame_migration_placement.py'],
            expected='原收集case集合不减少且全部通过，错误码/profile/日志边界、四种container yaw、wire身份和单位拒绝等价；仅改import不算完成。'),
        'V4': dict(scope='研究/历史工具归档',commands=[],
            expected='先冻结各工具输入、seed、旧scene和原输出hash；旧CLI归档后同输入单次重放等价。缺少原dump的case为not_evaluated，不能靠删专属测试获得PASS。'),
        'V5': dict(scope='ROS1专属过滤器归档',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_perception/test/test_observer_depth.py src/luggage_perception/test/test_observer_self_mask_tf_wait.py'],
            expected='旧模块/两个ROS1节点/专属fixture同批归档，活动安装/launch无旧消费者；当前采集时刻TF等待、失效拒绝和mask行为全部通过。外部用户inventory缺失为not_evaluated。'),
        'V6': dict(scope='整组wire/compatibility/profile退役',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_planning/test/test_hardware_packing_launch.py src/luggage_planning/test/test_isolated_pick_phases.py'],
            expected='先冻结G/历史fixture保留范围，端点census逐profile核对；新空prefix构建全部受影响依赖，保留IDL实例真实CDR往返、被删类型Python/头文件/typesupport动态符号均不存在，生产/诊断零误注册。具体构建包闭包、端点集合和CDR实例集需随最终删除清单冻结，未满足前不得dispatch。'),
        'V7': dict(scope='配置/场景迁移',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_description/test/test_scene_assets.py src/luggage_description/test/test_scene_tf_config_utils.py src/luggage_description/test/test_scene_tf_live.py src/luggage_description/test/test_container_geometry.py'],
            expected='每个launch默认值及配置资产解析通过，当前active scene变换/几何不变，历史fixture各用其scene；硬件/仿真profile显式区分。'),
        'V8': dict(scope='旧文档偏差和源码模式judge',commands=[
            'scripts/production/run.sh python3 -m pytest -q src/luggage_perception/test/eval/test_pf_a1_static_audit.py'],
            expected='源码模式测试只能证明审计器接口；真实privilege boundary的健康/非法GT控制必须另经正式CLI冻结并验证特定拒绝原因，单纯删除正则断言不能关闭RS缺陷。')
    }
    for value in profiles.values():
        value.update(executed_in_this_audit=False, verdict='not_evaluated', aggregation='每个确定性case一次，要求预先冻结的完整case集合逐项通过；不是成功率门限。', common_build_requirement='受影响源码干净或精确dirty manifest；新空安装prefix；实际import来源与源码hash相同；生产安装不由本审计覆盖。')
    (OUT/'ledger.json').write_text(json.dumps(dict(schema='architecture-evolution-audit-v1',revision=BASE,cases=CASES,verification_profiles=profiles,counts=dict(Counter(x['classification'] for x in CASES))),ensure_ascii=False,indent=2)+'\n')
    selected=['abdf8811','e40df980','7af40220','7bd6ac8e','4f8801bb','904a6de2','9e45b00a','07beb458','17859a72','437d9eaa','a7a47551','99989272','6c0cd41d','911e03d4','ea19c48c','ba3a1cde','27248965','a32800a6','9ea2c453','b96a0d23','493a454c','cffc2c23','299bd2b6','eab69ea0','341f0cc3']
    commits=json.loads((OUT/'commits.json').read_text())
    timeline=[]
    for rev in selected:
        timeline.append(next(x for x in commits if x['commit'].startswith(rev)))
    (OUT/'timeline.json').write_text(json.dumps(dict(order='narrative checkpoints; author date is not a topological or correctness proof',checkpoints=timeline),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(cases=len(CASES),dispositions=dict(Counter(x['disposition'] for x in CASES))),indent=2))


if __name__ == '__main__':
    main()
