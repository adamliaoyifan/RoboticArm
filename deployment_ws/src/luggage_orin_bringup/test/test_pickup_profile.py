"""Expand launch callbacks only. No process, device, middleware or simulator."""
from dataclasses import replace
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
from shutil import copyfile

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest

from luggage_description.pickup_profile import launch_pickup, resolve_pickup_profile
from luggage_description.runtime_profile import load_profile

ROOT = Path(__file__).resolve().parents[4]
DEVICE = ROOT / 'src/luggage_description/config/suction_contact_model.yaml'
CONFIG = ROOT / 'deployment_ws/config'
POLICY = CONFIG / 'g10_suction.yaml'
CAMERA = CONFIG / 'g10_camera_preview.yaml'
ROI = CONFIG / 'g10_pickup.yaml'


def module(name):
    path = ROOT / name
    spec = importlib.util.spec_from_file_location(path.stem, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def declare(entry, context):
    actions = entry.generate_launch_description().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return actions


def params(context, nodes, name):
    [node] = [n for n in nodes if n['name'] == name]
    values = evaluate_parameters(context, normalize_parameters(node['parameters']))
    return {k: v for params in values if isinstance(params, dict) for k, v in params.items()}


def simulation(ctx, monkeypatch):
    from luggage_gazebo import operation_launch
    sim = module('src/luggage_gazebo/launch/sim_world.launch.py')
    share = sim.get_package_share_directory
    monkeypatch.setattr(sim, 'get_package_share_directory', lambda pkg:
                        str(ROOT/'src/luggage_gazebo') if pkg == 'luggage_gazebo' else share(pkg))
    cfg = ctx.launch_configurations
    cfg['profile_config'] = str(ROOT/'src/luggage_gazebo/config/joint_operation.profile.yaml')
    declare(sim, ctx)
    resolved = sim._resolved_launch_config(ctx)
    assert operation_launch.validate_operation_selection(resolved)
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    nodes, _ = operation_launch.operation_composition(
        resolved, '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>')
    return [resolved, params(ctx, nodes, 'joint_operation_prepare')]


def devices(ctx, entry, monkeypatch):
    from luggage_planning.deploy import hardware_packing_launch
    cfg = ctx.launch_configurations
    consumers = []
    if entry == 'hardware_pick':
        cfg.update(planning_pipeline='joint_operation', frame_runtime='false', plan_only='true')
        hardware = module('src/luggage_planning/launch/hardware_pick.launch.py')
        for action in hardware.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(ctx)
            elif isinstance(action, OpaqueFunction):
                for child in action.execute(ctx) or ():
                    child.execute(ctx)
                if len(cfg.get('pickup_contact_hash', '')) == 64:
                    break
        monkeypatch.setattr(hardware_packing_launch, 'Node', lambda **kwargs: kwargs)
        consumers.append(params(ctx, hardware._frame_nodes(ctx), 'joint_operation_prepare'))
    else:
        monkeypatch.setenv('ROBOTICARM_ROOT', str(ROOT))
        orin = module('deployment_ws/src/luggage_orin_bringup/launch/orin_mapping.launch.py')
        [include] = [a for a in declare(orin, ctx) if isinstance(a, IncludeLaunchDescription)]
        actions = include.launch_description_source.get_launch_description(ctx).entities
        for action in actions:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(ctx)
        [pickup] = [a for a in actions if isinstance(a, IncludeLaunchDescription)
                    and 'pickup_mode' in dict(a.launch_arguments)]
        for assignment in pickup.execute(ctx):
            if not hasattr(assignment, 'entities'):
                assignment.execute(ctx)
    observe = module('src/luggage_perception/launch/pick_observe.launch.py')
    monkeypatch.setattr(observe, 'Node', lambda **kwargs: kwargs)
    [build] = [a for a in declare(observe, ctx) if isinstance(a, OpaqueFunction)]
    nodes = build.execute(ctx)
    consumers.append(params(ctx, nodes, 'luggage_detector'))
    roi = params(ctx, nodes, 'semantic_segmenter').get('pickup_region_file')
    assert roi == cfg['pickup_region_file']
    return consumers


@pytest.mark.parametrize('entry', ['sim_world', 'hardware_pick', 'orin_mapping'])
@pytest.mark.parametrize('scene', ['dynamic', 'g10'])
@pytest.mark.parametrize('copy', [False, True])
def test_launch_contact_identity(tmp_path, monkeypatch, entry, scene, copy):
    device, policy, region = [copyfile(path, tmp_path/path.name) if copy else path
                              for path in (DEVICE, POLICY, ROI)]
    context = LaunchContext()
    cfg = context.launch_configurations
    cfg.update(suction_contact_model_config=str(device), operation_run_dir=str(tmp_path/'run'))
    if scene == 'g10':
        cfg.update(pickup_policy=scene, preview_suction_file=str(policy))
    if entry == 'sim_world':
        consumers = simulation(context, monkeypatch)
    else:
        cfg.update(pickup_region_file=str(region))
        consumers = devices(context, entry, monkeypatch)
    replay = resolve_pickup_profile(DEVICE, scene=scene, environment='replay',
                                    suction_file=POLICY if scene == 'g10' else '')
    for consumer in consumers:
        actual = launch_pickup(consumer)
        assert consumer['pickup_contact_hash'] == actual.model.identity_hash == replay.model.identity_hash
        assert actual.source_sha256 == replay.source_sha256 == sha256(DEVICE.read_bytes()).hexdigest()
        assert actual.source == str(device.resolve())
        assert actual.model.measured_foam == (scene == 'g10')
    print(entry, copy, json.dumps(actual.as_dict(), sort_keys=True))


def test_policy_precedence_and_provenance(tmp_path):
    strict = resolve_pickup_profile(DEVICE, scene='strict')
    dynamic = resolve_pickup_profile(DEVICE)
    for profile, gates in [(strict, (8, 5, .90)), (dynamic, (20, 15, .70))]:
        model = profile.model
        assert (model.max_normal_tilt_deg, model.max_normal_deviation_p95_deg,
                model.min_connected_plane_fraction) == gates
        with pytest.raises(AttributeError):
            model.max_peak_to_valley_m = None
    assert strict.model.identity_hash != dynamic.model.identity_hash
    assert strict.source_sha256 == dynamic.source_sha256 != strict.model.identity_hash
    device = tmp_path/'device.yaml'
    device.write_text(DEVICE.read_text()+'\n# same values\n')
    changed = resolve_pickup_profile(device)
    assert changed.source_sha256 != dynamic.source_sha256
    assert changed.perception_sha256 == dynamic.perception_sha256
    preview = resolve_pickup_profile(DEVICE, scene='g10', suction_file=POLICY)
    limit = resolve_pickup_profile(DEVICE, scene='g10', suction_file=POLICY,
                                   overrides={'max_peak_to_valley_mm': 6})
    assert preview.model.max_peak_to_valley_m is None and limit.model.max_peak_to_valley_m == .006
    assert preview.model.identity_hash != limit.model.identity_hash
    from luggage_description.pickup_profile import pickup_parameters
    assert launch_pickup(pickup_parameters(limit)).model.identity_hash == limit.model.identity_hash
    with pytest.raises(ValueError):
        launch_pickup(dict(pickup_parameters(limit), pickup_peak="0.006m"))
    original = resolve_pickup_profile(DEVICE, scene='g4', suction_file=POLICY)
    assert original.model.max_peak_to_valley_m is None and not original.model.measured_foam
    assert original.model.identity_hash != preview.model.identity_hash


@pytest.mark.parametrize('setting', ['max_peak_to_valley_mm: .nan', 'max_peak_to_valley_mm: .inf',
    'max_peak_to_valley_mm: "6"', 'max_peak_to_valley_mm: 0', 'max_peak_to_valley_m: .006',
    'max_peak_to_valley_mm: 6\nmax_peak_to_valley_mm: 6',
    'max_peak_to_valley_mm: 6\nfootprint_size_xy_m: [.12, .12]'])
def test_invalid_scene(tmp_path, setting):
    file = tmp_path/'scene.yaml'
    file.write_text(setting)
    with pytest.raises(ValueError):
        resolve_pickup_profile(DEVICE, scene='g10', suction_file=file)


@pytest.mark.parametrize('field', ['control: true', 'max_peak_to_valley_m: .1', 'extra: .nan'])
def test_device_unknown_and_duplicate(tmp_path, field):
    file = tmp_path/'device.yaml'
    file.write_text(DEVICE.read_text()+'\n'+field)
    with pytest.raises(ValueError):
        resolve_pickup_profile(file)


def test_invalid_inputs_and_cross_environment(tmp_path):
    with pytest.raises(ValueError):
        resolve_pickup_profile(DEVICE, scene='g10')
    with pytest.raises(ValueError):
        resolve_pickup_profile(DEVICE, suction_file=POLICY)
    file = tmp_path/'device.yaml'
    file.write_text(DEVICE.read_text().replace('cell_size_m: 0.005', 'cell_size_m: 5'))
    with pytest.raises(ValueError):
        resolve_pickup_profile(file)
    file.write_text('pickup_policy: dynamic\npickup_policy: strict\n')
    with pytest.raises(ValueError):
        load_profile(file)
    for key in ('start_executor', 'use_vacuum', 'camera_tf', 'cell_size_m'):
        with pytest.raises(ValueError):
            resolve_pickup_profile(DEVICE, environment='replay', scene='g10',
                                   suction_file=POLICY, overrides={key: True})
    preview = dict(scene='g10', suction_file=POLICY, camera_file=CAMERA,
                   camera_sha256=json.loads(CAMERA.read_text())['profile_sha256'])
    with pytest.raises(ValueError):
        resolve_pickup_profile(DEVICE, environment='sim', **preview)
    camera = resolve_pickup_profile(DEVICE, **preview)
    other = resolve_pickup_profile(DEVICE, **preview, overrides={'max_peak_to_valley_mm': 6})
    assert camera.camera_sha256 == other.camera_sha256
    assert camera.perception_sha256 != other.perception_sha256
    with pytest.raises(ValueError, match='HASH_MISMATCH'):
        resolve_pickup_profile(DEVICE, expected_contact_hash=other.model.identity_hash, **preview)


def test_cross_digest_refused_before_planning():
    from luggage_perception.directed_suction_quality import DirectedSuctionContext
    from luggage_planning.joint_operation.contacts import contact_query
    from test_directed_suction_quality import context_inputs
    from test_directed_suction_service import request_and_context
    from luggage_msgs.msg import SuctionCandidate
    request, _ = request_and_context()
    model = resolve_pickup_profile(DEVICE).model
    other = resolve_pickup_profile(DEVICE, scene='g10', suction_file=POLICY).model
    domain, grid, _ = context_inputs()
    domain = replace(domain, contact_model_hash=model.identity_hash)
    directed = DirectedSuctionContext(domain, grid, model)
    assert directed.policy_sha256 == domain.contact_model_hash
    assert contact_query(domain, request.detection, request.queries, model, budget_s=1.)
    with pytest.raises(ValueError):
        DirectedSuctionContext(domain, grid, other)
    with pytest.raises(ValueError):
        contact_query(domain, request.detection, request.queries, other, budget_s=1.)

    request.detection.suction_candidates = [SuctionCandidate(model_version=other.model_version,
                                                               model_hash=other.identity_hash)]
    with pytest.raises(ValueError):
        contact_query(domain, request.detection, request.queries, model, budget_s=1.)


def test_acceptance_dry_run_explicit_selection_and_rollback(tmp_path):
    from luggage_mapping.prescan import FILES, digest
    from test_acceptance import run
    from ros2launch.api.api import parse_launch_arguments
    import shlex

    # Byte-checked stub for dry-run only. No map restore or device processes.
    for name in FILES:
        (tmp_path/name).write_bytes(b"dry-run")
    copyfile(ROOT/'src/luggage_description/config/scene_tf_site_20261210.yaml', tmp_path/'scene.yaml')
    (tmp_path/'metadata.json').write_text(json.dumps(dict(
        schema='orin_prescan_v2', checkpoint_sha256=digest(tmp_path/'map.checkpoint'),
        identity=dict(map_revision=1))))
    (tmp_path/'SHA256SUMS').write_text(''.join(f'{digest(tmp_path/f)}  {f}\n' for f in FILES))

    def expand(*args):
        text = run(*args, '--dry-run')
        cmd = shlex.split(next(line for line in text.splitlines() if line.startswith('env ')))
        mapping = dict(parse_launch_arguments(cmd[cmd.index('--with-map')+1:]))
        planning = json.loads(text.split('hardware_packing.launch.py ', 1)[1])
        assert planning['plan_only'] == 'true' and planning['start_executor'] == 'false'
        assert launch_pickup(mapping).model.identity_hash == launch_pickup(planning).model.identity_hash
        return launch_pickup(mapping, camera=True)

    strict = expand('local', '--pickup-policy', 'strict')
    assert strict.model.max_normal_tilt_deg == 8
    current = expand('g10', tmp_path)
    assert current.camera and current.model.measured_foam
    limited = expand('local', '--prescan', tmp_path, '--pickup-policy', 'g10', '--pickup-peak', '6mm')
    assert limited.model.max_peak_to_valley_m == .006 and not limited.camera
    for region in (ROI, copyfile(ROI, tmp_path/'region.yaml')):
        local = ('local', '--prescan', tmp_path, '--pickup-region', region)
        original = expand(*local)
        assert original.scene == 'dynamic' and original.model.max_peak_to_valley_m == .006
        rollback = expand(*local, '--pickup-policy', 'g4')
        assert not rollback.camera and not rollback.model.measured_foam
        assert rollback.model.max_peak_to_valley_m is None
