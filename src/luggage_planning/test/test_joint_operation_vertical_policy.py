"""The versioned vertical policy contract: strict parsing, typed defaults, V1 wiring gate."""
import json
import os
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest
import yaml

from luggage_planning.joint_operation.vertical_policy import (
    MAX_RELEASE_GAP_CANDIDATES,
    MAX_VERTICAL_PROFILES,
    MIN_PROFILE_ENTRY_OR_RETREAT_M,
    compatible_default_policy,
    default_policy_path,
    load_policy,
    resolve_runtime_policy,
)

SHIPPED = Path(__file__).resolve().parents[1] / 'config' / 'vertical_policy.yaml'


def adaptive_document():
    document = compatible_default_policy().as_dict()
    document['vertical'].update(mode='adaptive', guide_family='adaptive',
        release_gap_candidates_m=[0.050, 0.010, 0.015],
        profiles=[
            {'name': 'low_crossing', 'crossing_above_settled_m': 0.010,
             'entry_above_release_m': 0.020, 'retreat_above_release_m': 0.020},
            {'name': 'near_release_crossing', 'crossing_above_settled_m': 0.005,
             'entry_above_release_m': 0.030, 'retreat_above_release_m': 0.025},
        ])
    return document


def write_policy(tmp_path, document, name='policy.yaml'):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(document))
    return str(path)


def refuses(tmp_path, mutate, code, name='policy.yaml'):
    document = compatible_default_policy().as_dict()
    mutate(document)
    with pytest.raises(ValueError, match=code):
        load_policy(write_policy(tmp_path, document, name))


def test_builtin_default_matches_the_shipped_yaml():
    default = compatible_default_policy()
    assert load_policy(None) == default
    assert load_policy('') == default
    assert load_policy('   ') == default
    assert load_policy(SHIPPED) == default
    assert load_policy(str(SHIPPED)).digest == default.digest


def test_installed_share_path_resolves_through_the_ament_index(tmp_path, monkeypatch):
    (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/luggage_planning').write_text('')
    installed = tmp_path / 'share/luggage_planning/config'
    installed.mkdir(parents=True)
    (installed / 'vertical_policy.yaml').write_text(SHIPPED.read_text())
    monkeypatch.setenv('AMENT_PREFIX_PATH',
                       str(tmp_path) + os.pathsep + os.environ.get('AMENT_PREFIX_PATH', ''))
    assert default_policy_path() == installed / 'vertical_policy.yaml'
    assert load_policy(default_policy_path()) == compatible_default_policy()


def test_missing_installed_policy_refuses_rather_than_guessing(tmp_path, monkeypatch):
    (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/luggage_planning').write_text('')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    with pytest.raises(ValueError, match='VERTICAL_POLICY_UNREADABLE'):
        load_policy(default_policy_path())


def test_explicit_unreadable_and_malformed_files_refuse(tmp_path):
    with pytest.raises(ValueError, match='VERTICAL_POLICY_UNREADABLE'):
        load_policy(str(tmp_path / 'absent.yaml'))
    broken = tmp_path / 'broken.yaml'
    broken.write_text('vertical: [version: 1')
    with pytest.raises(ValueError, match='VERTICAL_POLICY_MALFORMED_YAML'):
        load_policy(str(broken))
    scalar = tmp_path / 'scalar.yaml'
    scalar.write_text('42\n')
    with pytest.raises(ValueError, match='VERTICAL_POLICY_DOCUMENT_REQUIRED'):
        load_policy(str(scalar))


def test_adaptive_policy_loads_typed_immutable_values(tmp_path):
    policy = load_policy(write_policy(tmp_path, adaptive_document()))
    assert policy.version == 1
    assert policy.vertical.mode == 'adaptive'
    assert policy.vertical.guide_family == 'adaptive'
    assert policy.vertical.release_gap_candidates_m == (0.050, 0.010, 0.015)
    assert [p.name for p in policy.vertical.profiles] == ['low_crossing', 'near_release_crossing']
    assert policy.vertical.profiles[0].crossing_above_settled_m == 0.010
    assert policy.vertical.profiles[0].entry_above_release_m == 0.020
    assert policy.vertical.profiles[0].retreat_above_release_m == 0.020
    assert policy.collision == compatible_default_policy().collision
    with pytest.raises(FrozenInstanceError):
        policy.vertical.mode = 'legacy'


def test_as_dict_is_json_typed_and_excludes_the_digest(tmp_path):
    policies = [compatible_default_policy(),
                load_policy(write_policy(tmp_path, adaptive_document(), name='asdict.yaml'))]
    for policy in policies:
        view = policy.as_dict()
        assert json.loads(json.dumps(view)) == view
        assert set(view) == {'version', 'vertical', 'collision'}
        assert 'digest' not in json.dumps(view)
        assert isinstance(view['vertical']['release_gap_candidates_m'][0], float)
        assert isinstance(view['version'], int)
    adaptive_view = policies[1].as_dict()
    assert isinstance(adaptive_view['vertical']['profiles'][0]['crossing_above_settled_m'], float)
    assert list(adaptive_view['vertical']['profiles'][0]) == [
        'name', 'crossing_above_settled_m', 'entry_above_release_m', 'retreat_above_release_m']


def test_digest_tracks_every_value_and_stays_stable(tmp_path):
    default = compatible_default_policy()
    assert load_policy(write_policy(tmp_path, adaptive_document())).digest != default.digest
    tweaked = compatible_default_policy().as_dict()
    tweaked['collision']['tool_arm_planning_margin_m'] = 0.003
    assert load_policy(write_policy(tmp_path, tweaked, name='margin.yaml')).digest != default.digest
    reordered = adaptive_document()
    reordered['vertical']['release_gap_candidates_m'] = [0.010, 0.050, 0.015]
    assert load_policy(write_policy(tmp_path, reordered, name='order.yaml')).digest != \
        load_policy(write_policy(tmp_path, adaptive_document(), name='plain.yaml')).digest
    assert load_policy(SHIPPED).digest == load_policy(SHIPPED).digest


def test_unit_errors_reject_millimetre_values_and_ceiling(tmp_path):
    def gap_in_mm(document):
        document['vertical'].update(mode='adaptive', guide_family='legacy',
                                    release_gap_candidates_m=[0.050, 50.0])
    refuses(tmp_path, gap_in_mm, 'VERTICAL_POLICY_GAP_ABOVE_CEILING')
    refuses(tmp_path, lambda d: d['vertical'].update(mode='adaptive', guide_family='legacy',
                                                     release_gap_candidates_m=[0.060]),
            'VERTICAL_POLICY_GAP_ABOVE_CEILING')


def test_boolean_numbers_nan_and_strings_refuse(tmp_path):
    refuses(tmp_path, lambda d: d['collision'].update(tool_arm_planning_margin_m=True),
            'VERTICAL_POLICY_NUMBER_REQUIRED')
    refuses(tmp_path, lambda d: d['vertical'].update(
        mode='adaptive', guide_family='legacy', release_gap_candidates_m=[0.050, False]),
        'VERTICAL_POLICY_NUMBER_REQUIRED')
    refuses(tmp_path, lambda d: d['vertical'].update(
        mode='adaptive', guide_family='legacy', release_gap_candidates_m=[0.050, '0.010']),
        'VERTICAL_POLICY_NUMBER_REQUIRED')
    nan_document = compatible_default_policy().as_dict()
    nan_document['vertical'].update(mode='adaptive', guide_family='legacy',
                                    release_gap_candidates_m=[0.050, float('nan')])
    path = tmp_path / 'nan.yaml'
    path.write_text(yaml.safe_dump(nan_document))
    with pytest.raises(ValueError, match='VERTICAL_POLICY_NUMBER_REQUIRED'):
        load_policy(str(path))


def test_negative_and_zero_values_refuse(tmp_path):
    refuses(tmp_path, lambda d: d['vertical'].update(
        mode='adaptive', guide_family='legacy', release_gap_candidates_m=[0.050, -0.005]),
        'VERTICAL_POLICY_GAP_POSITIVE_REQUIRED')
    refuses(tmp_path, lambda d: d['vertical'].update(
        mode='adaptive', guide_family='legacy', release_gap_candidates_m=[0.050, 0.0]),
        'VERTICAL_POLICY_GAP_POSITIVE_REQUIRED')
    refuses(tmp_path, lambda d: d['collision'].update(collision_margin_m=-0.001),
            'VERTICAL_POLICY_MARGIN_NONNEGATIVE_REQUIRED')
    adaptive = adaptive_document()
    adaptive['vertical']['profiles'][0]['crossing_above_settled_m'] = 0.0
    with pytest.raises(ValueError, match='VERTICAL_POLICY_CROSSING_POSITIVE_REQUIRED'):
        load_policy(write_policy(tmp_path, adaptive, name='zero_crossing.yaml'))


def test_duplicate_gaps_and_duplicate_profiles_refuse(tmp_path):
    refuses(tmp_path, lambda d: d['vertical'].update(
        mode='adaptive', guide_family='legacy', release_gap_candidates_m=[0.050, 0.010, 0.010]),
        'VERTICAL_POLICY_DUPLICATE_GAP')
    duplicated = adaptive_document()
    duplicated['vertical']['profiles'][1]['name'] = 'low_crossing'
    with pytest.raises(ValueError, match='VERTICAL_POLICY_DUPLICATE_PROFILE_NAME'):
        load_policy(write_policy(tmp_path, duplicated, name='dupname.yaml'))
    triplicated = adaptive_document()
    triplicated['vertical']['profiles'][1].update(crossing_above_settled_m=0.010,
                                                  entry_above_release_m=0.020,
                                                  retreat_above_release_m=0.020)
    with pytest.raises(ValueError, match='VERTICAL_POLICY_DUPLICATE_PROFILE'):
        load_policy(write_policy(tmp_path, triplicated, name='duprow.yaml'))


def test_unknown_and_missing_fields_refuse(tmp_path):
    refuses(tmp_path, lambda d: d.update(surprise=1), 'VERTICAL_POLICY_UNKNOWN_FIELD')
    refuses(tmp_path, lambda d: d['vertical'].update(surprise=1), 'VERTICAL_POLICY_UNKNOWN_FIELD')
    refuses(tmp_path, lambda d: d['collision'].update(surprise=1), 'VERTICAL_POLICY_UNKNOWN_FIELD')
    refuses(tmp_path, lambda d: d.pop('version'), 'VERTICAL_POLICY_MISSING_FIELD')
    refuses(tmp_path, lambda d: d.pop('collision'), 'VERTICAL_POLICY_MISSING_FIELD')
    refuses(tmp_path, lambda d: d['vertical'].pop('guide_family'), 'VERTICAL_POLICY_MISSING_FIELD')

    def unknown_profile_field(document):
        document['vertical'] = adaptive_document()['vertical']
        document['vertical']['profiles'][0]['surprise'] = 1
    refuses(tmp_path, unknown_profile_field, 'VERTICAL_POLICY_UNKNOWN_FIELD',
            name='profile_unknown.yaml')

    def missing_profile_field(document):
        document['vertical'] = adaptive_document()['vertical']
        document['vertical']['profiles'][0].pop('retreat_above_release_m')
    refuses(tmp_path, missing_profile_field, 'VERTICAL_POLICY_MISSING_FIELD',
            name='profile_missing.yaml')


def test_mixed_and_unsupported_versions_refuse(tmp_path):
    refuses(tmp_path, lambda d: d.update(version=2), 'VERTICAL_POLICY_VERSION_UNSUPPORTED')
    refuses(tmp_path, lambda d: d.update(version='1'), 'VERTICAL_POLICY_VERSION_UNSUPPORTED')
    refuses(tmp_path, lambda d: d.update(version=True), 'VERTICAL_POLICY_VERSION_UNSUPPORTED')


def test_gap_and_profile_budget_bounds(tmp_path):
    def many_gaps(document):
        document['vertical'].update(mode='adaptive', guide_family='legacy',
                                    release_gap_candidates_m=[0.050] + [0.001 + 0.0005 * i
                                        for i in range(MAX_RELEASE_GAP_CANDIDATES)])
    refuses(tmp_path, many_gaps, 'VERTICAL_POLICY_TOO_MANY_GAPS')

    def many_profiles(document):
        document['vertical']['profiles'] = [
            {'name': f'p{i}', 'crossing_above_settled_m': 0.001 + 0.0001 * i,
             'entry_above_release_m': MIN_PROFILE_ENTRY_OR_RETREAT_M,
             'retreat_above_release_m': MIN_PROFILE_ENTRY_OR_RETREAT_M}
            for i in range(MAX_VERTICAL_PROFILES + 1)]
    refuses(tmp_path, many_profiles, 'VERTICAL_POLICY_TOO_MANY_PROFILES')

    full = adaptive_document()
    full['vertical']['release_gap_candidates_m'] = [0.050] + [0.001 + 0.0005 * i
        for i in range(MAX_RELEASE_GAP_CANDIDATES - 1)]
    full['vertical']['profiles'] = full['vertical']['profiles'][:1] + [
        {'name': f'p{i}', 'crossing_above_settled_m': 0.001 + 0.0001 * i,
         'entry_above_release_m': MIN_PROFILE_ENTRY_OR_RETREAT_M,
         'retreat_above_release_m': MIN_PROFILE_ENTRY_OR_RETREAT_M}
        for i in range(MAX_VERTICAL_PROFILES - 1)]
    policy = load_policy(write_policy(tmp_path, full, name='full.yaml'))
    assert len(policy.vertical.release_gap_candidates_m) == MAX_RELEASE_GAP_CANDIDATES
    assert len(policy.vertical.profiles) == MAX_VERTICAL_PROFILES


def test_entry_and_retreat_floor(tmp_path):
    adaptive = adaptive_document()
    adaptive['vertical']['profiles'][0]['entry_above_release_m'] = 0.019
    with pytest.raises(ValueError, match='VERTICAL_POLICY_ENTRY_RETREAT_FLOOR'):
        load_policy(write_policy(tmp_path, adaptive, name='entry.yaml'))
    adaptive = adaptive_document()
    adaptive['vertical']['profiles'][0]['retreat_above_release_m'] = 0.0199
    with pytest.raises(ValueError, match='VERTICAL_POLICY_ENTRY_RETREAT_FLOOR'):
        load_policy(write_policy(tmp_path, adaptive, name='retreat.yaml'))
    boundary = adaptive_document()
    boundary['vertical']['profiles'][0].update(entry_above_release_m=0.020,
                                               retreat_above_release_m=0.020)
    assert load_policy(write_policy(tmp_path, boundary, name='boundary.yaml'))


def test_profile_names_and_shapes(tmp_path):
    anonymous = adaptive_document()
    anonymous['vertical']['profiles'][0]['name'] = '   '
    with pytest.raises(ValueError, match='VERTICAL_POLICY_PROFILE_NAME_REQUIRED'):
        load_policy(write_policy(tmp_path, anonymous, name='nameless.yaml'))
    refuses(tmp_path, lambda d: d['vertical'].update(profiles='rows'),
            'VERTICAL_POLICY_PROFILE_LIST_REQUIRED')


def test_legacy_mode_is_frozen_to_the_original_constants(tmp_path):
    refuses(tmp_path, lambda d: d['vertical'].update(release_gap_candidates_m=[0.010, 0.050]),
            'VERTICAL_POLICY_LEGACY_MODE_FIXED')
    refuses(tmp_path, lambda d: d['vertical'].update(guide_family='adaptive'),
            'VERTICAL_POLICY_LEGACY_MODE_FIXED')
    refuses(tmp_path, lambda d: d['vertical'].update(profiles=[
        {'name': 'p', 'crossing_above_settled_m': 0.010,
         'entry_above_release_m': 0.020, 'retreat_above_release_m': 0.020}]),
        'VERTICAL_POLICY_LEGACY_MODE_FIXED')
    refuses(tmp_path, lambda d: d['vertical'].update(mode='joint'), 'VERTICAL_POLICY_MODE_UNSUPPORTED')
    refuses(tmp_path, lambda d: d['vertical'].update(guide_family='raw'),
            'VERTICAL_POLICY_GUIDE_FAMILY_UNSUPPORTED')


def test_adaptive_mode_requires_the_50mm_control_and_consistent_guide_family(tmp_path):
    refuses(tmp_path, lambda d: d['vertical'].update(mode='adaptive', guide_family='legacy',
                                                     release_gap_candidates_m=[0.010]),
            'VERTICAL_POLICY_GAP_CONTROL_REQUIRED')
    refuses(tmp_path, lambda d: d['vertical'].update(mode='adaptive', guide_family='legacy', profiles=[
        {'name': 'p', 'crossing_above_settled_m': 0.010,
         'entry_above_release_m': 0.020, 'retreat_above_release_m': 0.020}]),
        'VERTICAL_POLICY_PROFILES_NEED_ADAPTIVE_GUIDE')
    refuses(tmp_path, lambda d: d['vertical'].update(mode='adaptive', guide_family='adaptive',
                                                     profiles=[]),
            'VERTICAL_POLICY_PROFILE_SET_REQUIRED')
    legacy_guided = adaptive_document()
    legacy_guided['vertical']['guide_family'] = 'legacy'
    legacy_guided['vertical']['profiles'] = []
    policy = load_policy(write_policy(tmp_path, legacy_guided, name='legacy_guided.yaml'))
    assert policy.vertical.guide_family == 'legacy' and policy.vertical.profiles == ()


def test_tool_arm_margin_can_only_rise(tmp_path):
    refuses(tmp_path, lambda d: d['collision'].update(tool_arm_planning_margin_m=0.0015),
            'VERTICAL_POLICY_TOOL_ARM_MARGIN_FLOOR')
    raised = compatible_default_policy().as_dict()
    raised['collision']['tool_arm_planning_margin_m'] = 0.003
    policy = load_policy(write_policy(tmp_path, raised, name='raised.yaml'))
    assert policy.collision.tool_arm_planning_margin_m == 0.003


def test_resolve_runtime_policy_gate(tmp_path):
    default = compatible_default_policy()
    assert resolve_runtime_policy({}) == default
    assert resolve_runtime_policy({'operation_vertical_policy_file': ''}) == default
    assert resolve_runtime_policy({'operation_vertical_policy_file': None}) == default
    assert resolve_runtime_policy({'operation_vertical_policy_file': str(SHIPPED)}) == default
    adaptive = write_policy(tmp_path, adaptive_document(), name='adaptive.yaml')
    with pytest.raises(ValueError, match='VERTICAL_POLICY_REQUIRES_OBSERVED_CPP'):
        resolve_runtime_policy({'operation_vertical_policy_file': adaptive})
    with pytest.raises(ValueError, match='VERTICAL_POLICY_UNREADABLE'):
        resolve_runtime_policy({'operation_vertical_policy_file': str(tmp_path / 'gone.yaml')})


@pytest.mark.parametrize("line", ["version: 1", "  tool_arm_planning_margin_m: 0.003"])
def test_repeated_keys_cannot_override_policy(tmp_path, line):
    path = tmp_path / 'duplicate.yaml'
    path.write_text(yaml.safe_dump(compatible_default_policy().as_dict(), sort_keys=False) + line + '\n')
    with pytest.raises(ValueError, match='VERTICAL_POLICY_DUPLICATE_FIELD'):
        load_policy(path)
