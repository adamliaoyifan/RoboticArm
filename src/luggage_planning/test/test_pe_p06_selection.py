from dataclasses import replace
import hashlib
import json

import pytest

from luggage_planning.joint_operation.ranker_selection import resolve_prepare_selection
from luggage_planning.joint_operation.search_configuration import SearchConfiguration


@pytest.mark.parametrize('mode', ['canonical', 'batched'])
@pytest.mark.parametrize('policy', ['legacy', 'priority'])
def test_bound_configuration_preserves_native_ids(mode, policy, tmp_path):
    base = SearchConfiguration(mode=mode, placement_policy=policy)
    assert base.identity == hashlib.sha256(repr(base).encode()).hexdigest()
    assert resolve_prepare_selection({}.get, mode, 'scene').position_ranker == 'native'
    weights = tmp_path/'model.safetensors'
    weights.write_bytes(b'test')
    metadata = dict(architecture='linear-v1', features='position-v1', normalization='identity-v1',
                    columns=['x_container_m', 'y_container_m', 'z_container_m', 'swapped_xy'],
                    geometry='scene', weights_sha256=hashlib.sha256(b'test').hexdigest(), dtype='float32')
    (tmp_path/'model.json').write_text(json.dumps(metadata))
    identities = {base.identity, replace(base, prune_certified_layout_ties=True).identity}
    for variant in ('learned', 'hybrid'):
        params = dict(policy_weights=str(weights), position_ranker=variant)
        selection = resolve_prepare_selection(params.get, mode, 'scene')
        identity = (variant, selection.weights_sha256, selection.manifest_sha256)
        ranked = replace(base, ranker_identity=identity)
        identities.add(ranked.identity)
        identities.add(replace(ranked, prune_certified_layout_ties=True).identity)
        with pytest.raises(ValueError, match='GEOMETRY'):
            resolve_prepare_selection(params.get, mode, 'other')
        params['policy_manifest_sha256'] = 'stale'
        with pytest.raises(ValueError, match='CHANGED_AFTER_LAUNCH'):
            resolve_prepare_selection(params.get, mode, 'scene')
    assert len(identities) == 6
