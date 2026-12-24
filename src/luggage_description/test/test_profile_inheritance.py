"""Inheritance preserves the flat profile contract and replay receipts."""
import pytest

from luggage_description.operation_defaults import FrozenOperation, resolve_operation
from luggage_description.runtime_profile import canonical_hash, load_profile


def test_relative_bases_precedence_and_receipt(tmp_path):
    configs = tmp_path / 'settings'
    configs.mkdir()
    base = configs / 'base.yaml'
    base.write_text('runtime: {gui: false, operation_candidate_limit: 12, use_rviz: true}\n')
    (configs / 'child.yaml').write_text('extends: base.yaml\noperation_candidate_limit: 24\n')
    leaf = tmp_path / 'profile.yaml'
    leaf.write_text('extends: settings/child.yaml\nuse_rviz: false\n')
    profile = load_profile(leaf)
    resolved = resolve_operation('/share', profile, {'gui': True})
    assert resolved['operation_candidate_limit'] == '24'
    assert resolved.sources['operation_candidate_limit'] == 'settings/child.yaml'
    assert resolved['use_rviz'] == 'false' and resolved.sources['use_rviz'] == 'profile'
    assert resolved['gui'] == 'true' and resolved.sources['gui'] == 'CLI'
    base.write_text('gui: true\n')
    assert FrozenOperation.restore(resolved.receipt(), resolved.digest).digest == resolved.digest
    # Existing flat receipts do not depend on the current base or a new field.
    old = {'resolved': {'operation_candidate_limit': '8'}, 'sources': {'operation_candidate_limit': 'profile'}}
    assert FrozenOperation.restore(old, canonical_hash(old)).receipt() == old


@pytest.mark.parametrize('base, error', [
    ('operation_unrecognized_key: true', 'UNKNOWN_PROFILE_SETTING'),
    ('gui: true\ngui: false', 'DUPLICATE'),
    ('a: {gui: true}\nb: {gui: false}', 'DUPLICATE'),
    ('extends: profile.yaml', 'CYCLIC_PROFILE'),
    ('extends: ./base.yaml', 'CYCLIC_PROFILE'),
    ('extends: []', 'INVALID_PROFILE_BASE'),
    ('extends: package://missing_arm_profile_package/base.yaml', 'MISSING_PROFILE'),
    ('extends: package://luggage_description/../base.yaml', 'INVALID_PROFILE_BASE'),
    (None, 'MISSING_PROFILE'),
])
def test_bad_bases_fail_before_launch(tmp_path, base, error):
    if base is not None:
        (tmp_path / 'base.yaml').write_text(base)
    leaf = tmp_path / 'profile.yaml'
    leaf.write_text('extends: base.yaml\nuse_rviz: false\n')
    with pytest.raises(ValueError, match=error):
        resolve_operation('/share', load_profile(leaf), {'gui': False})


@pytest.mark.parametrize('embedded, error', [
    ('extends: missing.yaml', 'INVALID_PROFILE_BASE'),
    ('gui: true\ngui: false', 'DUPLICATE'),
    ('unknown: 1', 'UNKNOWN_PROFILE_SETTING'),
])
def test_frozen_bases_remain_self_contained_and_strict(tmp_path, embedded, error):
    import yaml

    staged = tmp_path / 'input_profile.yaml'
    staged.write_text(yaml.safe_dump({'__frozen_bases__': [dict(source='base.yaml', yaml=embedded)]}))
    with pytest.raises(ValueError, match=error):
        resolve_operation('/share', load_profile(staged), {})
