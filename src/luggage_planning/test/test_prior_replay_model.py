"""Exercise recorded model selection and the read-only launch handoff without ROS nodes."""
from hashlib import md5, sha256
import json
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest
import rclpy

from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_msgs.srv import CheckGraspLocalPaths, CheckPlacementToolV2, PreparePlacementPriorV2
from luggage_planning.placement_prior.evidence import PriorEvidenceRecorder
from luggage_planning.placement_prior.replay_model import capture_model, verified_model


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE.parents[1] / 'scripts/placement_prior'
CONFIG = Path(get_package_share_directory('luggage_description')) / 'config'
SITE = CONFIG / 'scene_tf_site_20261210.yaml'
REVISION = md5(SITE.read_bytes()).hexdigest()


@pytest.fixture(scope='module')
def installed():
    xml, _ = expand_and_patch(str(CONFIG.parent / 'urdf/elfin_s20_with_camera.urdf.xacro'),
                              config_path=str(SITE), xacro_args=[])
    semantic = (CONFIG / 'S20_with_camera.srdf').read_bytes().replace(
        b'name="elfin_s20_with_camera"', b'name="S20"', 1)
    return sha256(xml.encode() + semantic).hexdigest(), semantic


@pytest.fixture
def pair(tmp_path, installed):
    digest, semantic = installed
    share = Path(get_package_share_directory('luggage_planning'))
    xml = (share / 'data/hardware/site_20261210.xml').read_bytes()
    folder = tmp_path / 'model'
    folder.mkdir()
    (folder / 'robot.urdf').write_bytes(xml + b'\r\n')
    (folder / 'robot.srdf').write_bytes(semantic)
    return folder, sha256(xml + b'\r\n' + semantic).hexdigest(), digest


def capture(folder, digest, wrong=None):
    record = PriorEvidenceRecorder(folder)
    record('prepare_request', PreparePlacementPriorV2.Request(request_id='prior'))
    response = PreparePlacementPriorV2.Response(model_sha256=digest)
    response.surface.identity.scene_revision = REVISION
    for kind, message in (
        ('collision_request', CheckPlacementToolV2.Request(model_sha256=digest, tcp_poses=[Pose()])),
        ('collision_response', CheckPlacementToolV2.Response(model_sha256=digest)),
        ('collision_local_request', CheckGraspLocalPaths.Request(model_sha256=digest)),
        ('collision_local_response', CheckGraspLocalPaths.Response(model_sha256=digest)),
        ('prepare_response', response),
    ):
        if kind == wrong:
            message.model_sha256 = '0' * 64
        record(kind, message)
    return [json.loads(line) for line in (folder / 'boundaries.jsonl').read_text().splitlines()]


@pytest.mark.parametrize('explicit', [True, False])
def test_matching_capture(tmp_path, pair, explicit):
    folder, archived, installed = pair
    model_dir, digest = (folder, archived) if explicit else (None, installed)
    rows = capture(tmp_path / 'record', digest)
    sources = {}
    model, response, tools = capture_model(tmp_path / 'record', rows, SITE, model_dir, sources)
    assert model.sha256 == response.model_sha256 == tools[0][1].model_sha256 == digest
    assert set(sources) == {str(tmp_path / 'record' / row['file']) for row in rows[1:]}


@pytest.mark.parametrize('missing', ['robot.urdf', 'robot.srdf'])
def test_no_partial_model_fallback(pair, missing):
    folder, _, installed = pair
    (folder / missing).unlink()
    with pytest.raises(FileNotFoundError):
        verified_model(SITE, installed, folder)


def test_changed_scene_and_missing_receipts(pair, tmp_path):
    folder, digest, _ = pair
    other = CONFIG / 'diagnostics/scene_tf_deploy_update.yaml'
    rows = capture(tmp_path / 'record', digest)
    with pytest.raises(ValueError, match='prior scene'):
        capture_model(tmp_path / 'record', rows, other, folder, {})
    rigid_only = rows[1:2]
    model, prepared, rigid = capture_model(tmp_path / 'record', rigid_only, SITE, folder, {}, heading=True)
    assert prepared is None and model.sha256 == rigid[0][1].model_sha256 == digest
    with pytest.raises(ValueError, match='world_base'):
        capture_model(tmp_path / 'record', rigid_only, other, folder, {}, heading=True)
    with pytest.raises(ValueError, match='Prepare response'):
        capture_model(tmp_path / 'record', rigid_only, SITE, folder, {})
    with pytest.raises(FileNotFoundError):
        capture_model(tmp_path / 'absent', rows, SITE, folder, {})


def heading_response(digest, segment):
    reply = PreparePlacementPriorV2.Response(reason='ValueError: NO_CONFIRMED_OCC_SNAPSHOT')
    if segment == 'cancelled':
        reply.reason = 'RuntimeError: Cancelled: prior job superseded'
    if segment in ('tool', 'wrong_model', 'wrong_scene', 'empty_success'):
        reply.success = True
        reply.reason = 'OK'
    if segment in ('tool', 'wrong_model', 'wrong_scene'):
        reply.model_sha256 = '0' * 64 if segment == 'wrong_model' else digest
        reply.surface.identity.scene_revision = 'other' if segment == 'wrong_scene' else REVISION
    return reply


def heading_capture(folder, digest, segments):
    record = PriorEvidenceRecorder(folder)
    for segment in segments:
        record('prepare_request', PreparePlacementPriorV2.Request(request_id='prior'))
        if segment in ('tool', 'missing'):
            record('collision_request', CheckPlacementToolV2.Request(model_sha256=digest, tcp_poses=[Pose()]))
            record('collision_response', CheckPlacementToolV2.Response(model_sha256=digest))
        record('prepare_response', heading_response(digest, segment))
    return [json.loads(line) for line in (folder / 'boundaries.jsonl').read_text().splitlines()]


@pytest.mark.parametrize('explicit', [True, False])
def test_heading_preserves_tools_across_independent_prepare_refusals(tmp_path, pair, explicit):
    folder, archived, installed = pair
    model_dir, digest = (folder, archived) if explicit else (None, installed)
    root = tmp_path / 'boundaries'
    rows = heading_capture(root, digest, ['refused', 'tool', 'refused', 'tool', 'refused'])
    sources = {}
    model, response, tools = capture_model(root, rows, SITE, model_dir, sources, heading=True)
    assert model.sha256 == response.model_sha256 == digest
    assert [path for path, _ in tools] == [root / row['file'] for row in rows
                                           if row['boundary'] == 'collision_request']
    assert len(tools) == 2
    assert all(request.model_sha256 == digest for _, request in tools)
    assert set(sources) == {str(root / row['file']) for row in rows if row['boundary'] != 'prepare_request'}
    with pytest.raises(ValueError, match='prior scene'):
        capture_model(root, rows, SITE, model_dir, {})


@pytest.mark.parametrize('segment,reason', [
    ('missing', 'prior scene'),
    ('wrong_model', 'model identities disagree'),
    ('wrong_scene', 'prior scene'),
    ('empty_success', 'prior scene'),
])
def test_heading_rejects_missing_tool_identity_or_conflicting_claim(tmp_path, pair, segment, reason):
    folder, digest, _ = pair
    root = tmp_path / 'boundaries'
    rows = heading_capture(root, digest, ['tool', segment, 'refused'])
    with pytest.raises(ValueError, match=reason):
        capture_model(root, rows, SITE, folder, {}, heading=True)


def overlapping_capture(root, digest, replies):
    record = PriorEvidenceRecorder(root)
    record('prepare_request', PreparePlacementPriorV2.Request(request_id='prefetch'))
    record('collision_request', CheckPlacementToolV2.Request(request_id='prior-tool-1',
                                                           model_sha256=digest, tcp_poses=[Pose()]))
    record('prepare_request', PreparePlacementPriorV2.Request(request_id='foreground'))
    record('collision_response', CheckPlacementToolV2.Response(request_id='prior-tool-1', model_sha256=digest))
    for reply in replies:
        record('prepare_response', heading_response(digest, reply))
    record('prepare_request', PreparePlacementPriorV2.Request(request_id='independent'))
    record('prepare_response', heading_response(digest, 'refused'))
    return [json.loads(line) for line in (root / 'boundaries.jsonl').read_text().splitlines()]


@pytest.mark.parametrize('replies', [
    ('cancelled', 'refused'), ('refused', 'cancelled'), ('tool', 'refused'), ('cancelled', 'tool'),
])
def test_heading_requires_identity_through_overlapping_prepares(tmp_path, pair, replies):
    folder, digest, _ = pair
    root = tmp_path / 'boundaries'
    rows = overlapping_capture(root, digest, replies)
    with pytest.raises(ValueError, match='prior scene'):
        capture_model(root, rows, SITE, folder, {}, heading=True)


@pytest.mark.parametrize('explicit', [True, False])
@pytest.mark.parametrize('position', [0, 3, 4, 6])
def test_heading_rejects_unassigned_or_ambiguous_tool(tmp_path, pair, explicit, position):
    folder, archived, installed = pair
    model_dir, digest = (folder, archived) if explicit else (None, installed)
    root = tmp_path / 'boundaries'
    rows = overlapping_capture(root, digest, ('cancelled', 'tool' if position == 3 else 'refused'))
    boundaries = [row for row in rows if row['boundary'].startswith('prepare_')]
    tool = next(row for row in rows if row['boundary'] == 'collision_request')
    boundaries.insert(position, tool)
    with pytest.raises(ValueError, match='prior scene|outside Prepare'):
        capture_model(root, boundaries, SITE, model_dir, {}, heading=True)


@pytest.mark.parametrize('missing', ['prepare_request', 'prepare_response'])
def test_heading_requires_balanced_prepare_records(tmp_path, pair, missing):
    folder, digest, _ = pair
    root = tmp_path / 'boundaries'
    rows = heading_capture(root, digest, ['tool', 'refused'])
    rows = [row for i, row in enumerate(rows) if i < 4 or row['boundary'] != missing]
    with pytest.raises(ValueError, match='Prepare response'):
        capture_model(root, rows, SITE, folder, {}, heading=True)


def test_heading_permits_independent_refusal_after_overlapping_prepares(tmp_path, pair):
    folder, digest, _ = pair
    root = tmp_path / 'boundaries'
    rows = overlapping_capture(root, digest, ('tool', 'tool'))
    model, response, tools = capture_model(root, rows, SITE, folder, {}, heading=True)
    assert model.sha256 == response.model_sha256 == digest
    assert [tool.request_id for _, tool in tools] == ['prior-tool-1']


@pytest.mark.parametrize('explicit', [True, False])
@pytest.mark.parametrize('script,wrong', [
    ('exact_prior_replay', None),
    ('replay_local_grasps', None),
    ('tool_heading_replay', None),
    ('exact_prior_replay', 'collision_request'),
    ('replay_local_grasps', 'collision_request'),
    ('tool_heading_replay', 'collision_response'),
    ('exact_prior_replay', 'prepare_response'),
    ('tool_heading_replay', 'collision_local_request'),
    ('replay_local_grasps', 'collision_local_response'),
])
def test_disagreement_stops_before_ros(pair, tmp_path, monkeypatch, script, wrong, explicit):
    folder, archived, installed = pair
    digest = archived if explicit else installed
    if wrong is None:
        digest = installed if explicit else archived
    capture(tmp_path / ('boundaries' if script == 'tool_heading_replay' else 'prior_boundaries'),
            digest, wrong)
    argv = [script, '--capture', str(tmp_path), '--scene-tf', str(SITE), '--output', str(tmp_path / 'out')]
    if explicit:
        argv += ['--model-dir', str(folder)]
    if script == 'exact_prior_replay':
        argv += ['--surface-directory', str(tmp_path)]
    if script == 'replay_local_grasps':
        argv += ['--request-id', 'prior']
    monkeypatch.syspath_prepend(str(SCRIPTS))
    monkeypatch.setattr('process_guard.dedicated_domain_processes', lambda domain: [])
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setattr(sys, 'argv', argv)
    monkeypatch.setattr(rclpy, 'init', lambda: pytest.fail('unexpected ROS initialization'))
    reason = 'model differs' if wrong is None else 'model identities disagree'
    with pytest.raises(ValueError, match=reason):
        runpy.run_path(str(SCRIPTS / (script + '.py')), run_name='__main__')
    assert not (tmp_path / 'out').exists()


def test_read_only_sidecar(pair, tmp_path, monkeypatch):
    folder, digest, installed = pair
    command = runpy.run_path(str(SCRIPTS / 'exact_prior_replay.py'))['_prior_command']
    monkeypatch.setattr('launch_ros.actions.Node', lambda **node: node)
    sidecar = runpy.run_path(str(PACKAGE / 'launch/placement_prior.launch.py'))
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    args = SimpleNamespace(scene_tf=SITE, model_dir=folder, output=tmp_path)

    def parameters(**overrides):
        context = LaunchContext()
        argv = command(args, REVISION, digest)
        context.launch_configurations.update(arg.split(':=', 1) for arg in argv[4:])
        context.launch_configurations.update(overrides)
        for action in sidecar['generate_launch_description']().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        nodes = sidecar['_nodes'](context)
        assert [node['executable'] for node in nodes] == [
            'grasp_local_check_node', 'placement_tool_check_node', 'place_prior_node.py']
        return [evaluate_parameters(context, normalize_parameters([n['parameters'][0]]))[0] for n in nodes]

    for model in parameters():
        assert model['robot_description'].encode() == (folder / 'robot.urdf').read_bytes()
        assert model['robot_description_semantic'].encode() == (folder / 'robot.srdf').read_bytes()
    with pytest.raises(ValueError, match='model differs'):
        parameters(replay_model_sha256=installed)
    for change in (dict(map_parameter_service='/cargo_volume_mapper/get_parameters'),
                   dict(evidence_dir=''), dict(frame_scene_revision='stale'),
                   dict(replay_model_dir=''), dict(replay_model_sha256='')):
        with pytest.raises(ValueError, match='isolated'):
            parameters(**change)
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    with pytest.raises(ValueError, match='isolated'):
        parameters()
    args.model_dir = None
    for model in parameters(map_parameter_service='/cargo_volume_mapper/get_parameters', evidence_dir=''):
        assert sha256((model['robot_description'] + model['robot_description_semantic']).encode()).hexdigest() == installed
