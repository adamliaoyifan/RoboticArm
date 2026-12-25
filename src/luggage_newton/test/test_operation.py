"""Offline checks for the Newton operation startup module."""
import os
from pathlib import Path

import pytest

from luggage_newton.entity import Arrival
from luggage_sim_runtime.driver_command import newton_driver_command as driver_command
from luggage_sim_runtime.supervision import driver_facts


CYCLE_MANIFEST = dict(outcome='FULL_CYCLE_PASS', capture_complete=True,
                      stop_classification=None, completed_boxes=[
                          dict(index=1, success=True)], reason='')


def _share_available():
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('luggage_sim_runtime')
        return True
    except Exception:
        return False


def test_startup_without_start_is_the_only_ready_verdict():
    manifest = dict(CYCLE_MANIFEST, outcome='READY_ONLY', completed_boxes=[])
    assert driver_facts(manifest, 0, start=False)['status'] == 'STARTUP_READY'
    assert driver_facts(manifest, 0, start=True)['status'] == 'INCOMPLETE'
    assert driver_facts(manifest, 1, start=False)['status'] == 'INCOMPLETE'


def test_single_completed_cycle_is_the_only_pass_verdict():
    assert driver_facts(CYCLE_MANIFEST, 0, start=True)['status'] == 'DRIVER_COMPLETED'
    assert driver_facts(dict(CYCLE_MANIFEST, capture_complete=False), 0,
                        start=True)['status'] == 'INCOMPLETE'
    two_boxes = dict(CYCLE_MANIFEST, completed_boxes=[
        dict(index=1, success=True), dict(index=2, success=True)])
    assert driver_facts(two_boxes, 0, start=True)['status'] == 'INCOMPLETE'
    assert driver_facts(dict(CYCLE_MANIFEST, outcome='BOX_LIMIT_REACHED'), 0,
                        start=True)['status'] == 'INCOMPLETE'


def test_multi_box_sequences_complete_only_when_every_box_loaded():
    boxes = [dict(index=1, success=True), dict(index=2, success=True)]
    assert driver_facts(dict(CYCLE_MANIFEST, outcome='TWO_BOX_PASS',
                             completed_boxes=boxes), 0, start=True)['status'] == 'DRIVER_COMPLETED'
    boxes.append(dict(index=3, success=True))
    assert driver_facts(dict(CYCLE_MANIFEST, outcome='BOX_LIMIT_REACHED',
                             completed_boxes=boxes), 0, start=True)['status'] == 'DRIVER_COMPLETED'
    assert driver_facts(dict(CYCLE_MANIFEST, outcome='BOX_SEQUENCE_PROCESSED_WITH_SKIPS',
                             completed_boxes=boxes), 0, start=True)['status'] == 'INCOMPLETE'
    assert driver_facts(dict(CYCLE_MANIFEST, outcome='TWO_BOX_PASS',
                             completed_boxes=boxes[:1]), 0, start=True)['status'] == 'INCOMPLETE'


@pytest.mark.parametrize('classification,expected', [
    ('search_incomplete', 'INCOMPLETE'),
    ('execution_failed', 'INCOMPLETE'),
    ('observation_insufficient', 'INCOMPLETE'),
    ('unclassified_failure', 'INCOMPLETE'),
    ('resource_limit', 'INCOMPLETE'),
    (None, 'INCOMPLETE'),
])
def test_driver_classification_alone_is_not_a_native_refusal(classification, expected):
    manifest = dict(outcome='INCOMPLETE', capture_complete=True,
                    stop_classification=classification, reason='X')
    verdict = driver_facts(manifest, 1, start=True)
    assert verdict['status'] == expected
    assert verdict['stop_classification'] == classification


def test_missing_manifest_and_exception_stop_are_incomplete():
    assert driver_facts({}, 1, start=False)['status'] == 'INCOMPLETE'
    assert driver_facts({}, -9, start=True)['status'] == 'INCOMPLETE'


def test_driver_command_authorizes_motion_only_with_start():
    base = driver_command('/tmp/run', start=False)
    assert '--start' not in base
    assert base[base.index('--sim-engine') + 1] == 'mujoco'
    assert base[base.index('--map-initialization') + 1] == 'observed-only'
    assert base[base.index('--run-dir') + 1] == '/tmp/run'
    assert base[base.index('--evidence') + 1] == '/tmp/run/driver'
    assert '--start' in driver_command('/tmp/run', start=True)


def test_driver_keeps_engine_identity_and_v2_pickup():
    from luggage_msgs.srv import ClearCurrentBoxV2, FinalizeCurrentBoxV2, SpawnNextBoxV2
    from luggage_sim_runtime.pickup_protocol import JOINT_PROTOCOLS
    cmd = driver_command('/tmp/run', engine='mujoco', start=False)
    assert cmd[cmd.index('--sim-engine') + 1] == 'mujoco'
    protocol = JOINT_PROTOCOLS['mujoco']
    assert protocol.suffix == '_v2'
    assert (protocol.spawn, protocol.clear, protocol.finalize) == (
        SpawnNextBoxV2, ClearCurrentBoxV2, FinalizeCurrentBoxV2)


@pytest.mark.parametrize('engine', ['newton', 'isaaclab', 'gazebo'])
def test_driver_refuses_other_live_engines(engine):
    with pytest.raises(ValueError, match='UNKNOWN_SIMULATION_ENGINE'):
        driver_command('/tmp/run', engine=engine, start=True)


def test_newton_driver_command_carries_box_counts_and_failure_capture():
    single = driver_command('/tmp/run', start=True)
    assert '--box-count' not in single
    assert '--failure-hold-s' in single and single[single.index('--failure-hold-s') + 1] == '0.0'
    pair = driver_command('/tmp/run', start=True, box_count=2)
    assert pair[pair.index('--box-count') + 1] == '2'
    assert pair[pair.index('--failure-hold-s') + 1] == '0.0'
    capacity = driver_command('/tmp/run', start=True, box_count=3)
    assert capacity[capacity.index('--box-count') + 1] == '3'
    assert capacity[capacity.index('--failure-hold-s') + 1] == '25.0'


def test_open_operation_requires_domain_88_fresh_dir_and_valid_arrival(monkeypatch, tmp_path):
    from luggage_newton.operation import open_operation
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    with pytest.raises(ValueError, match='DOMAIN_88'):
        open_operation(tmp_path / 'run', tmp_path,
                       dict(model_name='carryon_1', generation=1),
                       tmp_path / 'profile.yaml').__enter__()
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    with pytest.raises(ValueError, match='fresh'):
        open_operation(tmp_path, tmp_path,
                       dict(model_name='carryon_1', generation=1),
                       tmp_path / 'profile.yaml').__enter__()
    with pytest.raises(ValueError, match='invalid arrival'):
        open_operation(tmp_path / 'run', tmp_path,
                       dict(model_name='', generation=1),
                       tmp_path / 'profile.yaml').__enter__()
    with pytest.raises(ValueError, match='invalid arrival'):
        open_operation(tmp_path / 'run', tmp_path,
                       dict(model_name='carryon_1', generation=0),
                       tmp_path / 'profile.yaml').__enter__()


def test_arrival_identity_contract_matches_the_newton_protocol_bounds():
    arrival = Arrival(model_name='carryon_123_1', generation=1)
    assert (arrival.model_name, arrival.generation) == ('carryon_123_1', 1)
    with pytest.raises(ValueError):
        Arrival('carryon_123_1', 2**31)
    with pytest.raises(ValueError):
        Arrival('', 1)


@pytest.mark.skipif(not _share_available(), reason='installed overlay required')
def test_observed_profile_resolves_and_passes_production_validation(tmp_path):
    from luggage_sim_runtime.operation_launch import validate_operation_selection
    from luggage_newton.operation import resolved_configuration
    profile = (Path(__file__).resolve().parents[3]
               / 'scripts/production/config/observed_cpp_vertical.yaml')
    config = resolved_configuration(profile, tmp_path / 'run')
    assert config['operation_run_dir'] == str(tmp_path / 'run')
    assert config['operation_o_sources'] == 'lidar'
    assert config['operation_cpp_decision'] == 'true'
    assert config['operation_vertical_policy_file'] == 'builtin_adaptive'
    assert config['operation_elevation_stats_enabled'] == 'true'
    assert config['operation_elevation_max_age_ms'] == '3600000'
    assert config['operation_support_policy'] == 'continuous_plane_contact_v2'
    assert validate_operation_selection(config) is True
    with pytest.raises(ValueError, match='LIDAR_ONLY'):
        from luggage_newton.operation import SceneRobot
        from luggage_sim_runtime.newton_operation_launch import newton_operation_composition
        newton_operation_composition(dict(config, operation_o_sources='rgbd'),
                                     SceneRobot('<robot name="S20"/>', .005, .005), '<robot/>')


@pytest.mark.skipif(not _share_available(), reason='installed overlay required')
def test_semantic_description_is_renamed_to_the_actual_robot():
    from luggage_newton.operation import semantic_for
    for name in ('S20', 'OTHER'):
        semantic = semantic_for('<robot name="%s"/>' % name)
        assert ('name="%s"' % name) in semantic
        assert 'name="elfin_s20_with_camera"' not in semantic


def test_native_refusal_requires_prepare_stop_without_dispatch():
    manifest = dict(outcome='INCOMPLETE', capture_complete=True, completed_boxes=[],
                    reason='RuntimeError:PREPARE:CPP_DECISION_REFUSED:SEARCH_DEADLINE')
    assert driver_facts(manifest, 1, start=True)['status'] == 'NATIVE_REFUSAL'
    manifest['records'] = [dict(file='0012_execute_goal.cdr')]
    assert driver_facts(manifest, 1, start=True)['status'] == 'INCOMPLETE'


def test_operation_resolution_is_strict_and_frozen(tmp_path):
    from luggage_description.operation_defaults import resolve_operation, FrozenOperation
    from luggage_description.runtime_profile import load_profile
    profile = tmp_path / 'profile.yaml'
    profile.write_text("a: {gui: false}\nb: {gui: true}")
    with pytest.raises(ValueError, match='DUPLICATE'):
        load_profile(profile)
    profile.write_text("gui: true\ngui: false")
    with pytest.raises(ValueError, match='DUPLICATE'):
        load_profile(profile)
    config = resolve_operation('/share', {'gui': False, 'box_count': 2}, {'box_count': '3'})
    assert config['gui'] == 'false' and config['box_count'] == '3'
    assert config.sources['gui'] == 'profile' and config.sources['box_count'] == 'CLI'
    assert config.sources['operation_run_dir'] == 'default'
    with pytest.raises(TypeError):
        config['gui'] = 'true'
    receipt = config.receipt()
    assert FrozenOperation.restore(receipt, config.digest).digest == config.digest
    receipt['resolved']['gui'] = 'true'
    with pytest.raises(ValueError, match='DIGEST'):
        FrozenOperation.restore(receipt, config.digest)
    for key, value in [('unknown', 0), ('gui', 'invalid'), ('cargo_map_resolution_m', -1),
                       ('operation_prepare_budget_s', '.nan'), ('box_count', 1.5),
                       ('eval_placement_inset_m', -1)]:
        with pytest.raises(ValueError):
            resolve_operation('/share', {key: value}, {key: '1'})
    with pytest.raises(ValueError, match='BOUNDED_SURFACE'):
        resolve_operation('/share', {'operation_lidar_ray_policy': 'bounded_surface'}, {})


def test_frozen_ratios_inherit_unset_profile_values(tmp_path, monkeypatch):
    import json
    from luggage_description.operation_ratios import OperationRatios, ratio_receipt, replay_ratios
    from luggage_newton.operation import resolved_configuration, frozen_configuration
    profile = Path(__file__).resolve().parents[3] / 'scripts/production/config/observed_cpp_vertical.yaml'
    output = tmp_path / 'operation'
    config = resolved_configuration(profile, output, post_place_min_coverage_ratio=.8)
    (tmp_path/'operation_profile.json').write_text(json.dumps(config.receipt()))
    monkeypatch.setenv('NEWTON_CONFIG_SHA256', config.digest)
    receipt = ratio_receipt(frozen_configuration(output))
    from luggage_description.operation_defaults import ARM_OPERATION_PROFILE
    assert receipt['setting_sources'] == dict(min_support_ratio=ARM_OPERATION_PROFILE,
                                               post_place_min_coverage_ratio='CLI')
    assert replay_ratios(receipt) == OperationRatios(.6, .8)
    other = resolved_configuration(profile, output, min_support_ratio=.8)
    monkeypatch.setenv('NEWTON_CONFIG_SHA256', other.digest)
    with pytest.raises(ValueError, match='DIGEST_MISMATCH'):
        frozen_configuration(output)


def test_declared_size_is_an_explicit_distinct_evaluation(tmp_path):
    from luggage_newton.operation import resolved_configuration
    from luggage_perception.declared_size import INPUT_SOURCE
    profile = Path(__file__).resolve().parents[3] / 'scripts/production/config/observed_cpp_vertical.yaml'
    measured = resolved_configuration(profile, tmp_path)
    declared = resolved_configuration(profile, tmp_path, eval_declared_size=True)
    assert measured['eval_declared_size'] == 'false'
    assert declared['eval_declared_size'] == 'true' and declared.digest != measured.digest
    assert '--eval-declared-size' in driver_command(tmp_path, start=True, eval_declared_size=True)
    assert '--eval-declared-size' not in driver_command(tmp_path, start=True)
    report = dict(CYCLE_MANIFEST, size_source=INPUT_SOURCE)
    assert driver_facts(report, 0, start=True)['status'] == 'DRIVER_COMPLETED_DECLARED_SIZE'


@pytest.mark.skipif(not _share_available(), reason='installed overlay required')
def test_placement_inset_is_an_explicit_distinct_evaluation(tmp_path):
    from luggage_newton.operation import resolved_configuration
    profile = Path(__file__).resolve().parents[3] / 'scripts/production/config/observed_cpp_vertical.yaml'
    nominal = resolved_configuration(profile, tmp_path)
    with pytest.raises(ValueError, match='INSET_REQUIRES_CLI'):
        resolved_configuration(profile, tmp_path, eval_placement_inset_m=.05)
    inset = resolved_configuration(profile, tmp_path, eval_declared_size=True, eval_placement_inset_m=.05)
    assert nominal['eval_placement_inset_m'] == '0.0'
    assert nominal.sources['eval_placement_inset_m'] == 'default'
    assert inset['eval_placement_inset_m'] == '0.05' and inset.digest != nominal.digest
    assert inset.sources['eval_placement_inset_m'] == 'CLI'
    smuggled = tmp_path / 'inset_profile.yaml'
    smuggled.write_text('eval_placement_inset_m: 0.05\n')
    with pytest.raises(ValueError, match='INSET_REQUIRES_CLI'):
        resolved_configuration(smuggled, tmp_path)
    with pytest.raises(ValueError, match='numeric'):
        resolved_configuration(profile, tmp_path, eval_placement_inset_m=-.01)
    with pytest.raises(ValueError, match='numeric'):
        resolved_configuration(profile, tmp_path, eval_placement_inset_m=float('nan'))


@pytest.mark.skipif(not _share_available(), reason='installed overlay required')
def test_local_attachment_snapshot_is_frozen_and_shared(tmp_path):
    from luggage_newton.operation import resolved_configuration
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    root = Path(__file__).resolve().parents[3]
    profile = root/'scripts/production/config/observed_cpp_vertical.yaml'
    source = tmp_path/'profile.yaml'
    source.write_bytes((root/'src/luggage_planning/config/attachment_local_45_35_5.yaml').read_bytes())
    config = resolved_configuration(profile, tmp_path/'operation', attachment_config=source)
    frozen = Path(config['attachment_geometry_config'])
    source.write_text('planar_padding_m: 0.01')
    assert load_attachment_geometry_policy(frozen).lower_margin_m == .005
    frozen.write_bytes(source.read_bytes())
    with pytest.raises(ValueError, match='DIGEST_MISMATCH'):
        load_attachment_geometry_policy(frozen)
    with pytest.raises(ValueError, match='LOCAL_AXIS_POLICY_REQUIRED'):
        resolved_configuration(profile, tmp_path/'operation', attachment_config=source)
