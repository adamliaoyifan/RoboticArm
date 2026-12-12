"""Bind a local model release to a search session without importing ML dependencies."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path


@dataclass(frozen=True)
class RankerSelection:
    position_ranker: str
    policy_weights: str
    search_mode: str
    weights_sha256: str = ''
    manifest_sha256: str = ''


def validate_selection(position_ranker, policy_weights, search_mode, geometry_hash=None):
    if position_ranker == 'native':
        if policy_weights:
            raise ValueError('NATIVE_FORBIDS_POLICY_WEIGHTS')
        return RankerSelection('native', '', search_mode)
    if position_ranker not in ('learned', 'hybrid'):
        raise ValueError('UNKNOWN_POSITION_RANKER')
    if search_mode not in ('batched', 'canonical'):
        raise ValueError('POSITION_RANKER_REQUIRES_BATCHED_SEARCH')
    path = Path(policy_weights)
    if not path.is_absolute() or '..' in path.parts or path.name != 'model.safetensors':
        raise ValueError('ABSOLUTE_MODEL_SAFETENSORS_REQUIRED')
    manifest = path.with_name('model.json')
    try:
        if not path.is_file() or not manifest.is_file() or manifest.stat().st_size > 1048576:
            raise ValueError('POLICY_RELEASE_REQUIRED')
        data = manifest.read_bytes()
        model = json.loads(data)
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1048576), b''):
                digest.update(chunk)
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError('INVALID_POLICY_RELEASE') from error
    if not isinstance(model, dict) or model.get('architecture') not in ('linear-v1', 'candidate-mlp-v1'):
        raise ValueError('UNSUPPORTED_POLICY_ARCHITECTURE')
    expected = dict(features='position-v1', dtype='float32',
                    normalization='identity-v1', weights_sha256=digest.hexdigest(),
                    columns=['x_container_m', 'y_container_m', 'z_container_m', 'swapped_xy'])
    if geometry_hash is not None:
        expected['geometry'] = geometry_hash
    for key, value in expected.items():
        if model.get(key) != value:
            raise ValueError('POLICY_MISMATCH_' + key.upper())
    return RankerSelection(position_ranker, str(path), search_mode, digest.hexdigest(),
                           hashlib.sha256(data).hexdigest())


def resolve_prepare_selection(param, mode, geometry_hash):
    selection = validate_selection(param('position_ranker', 'native'), param('policy_weights', ''),
                                   mode, geometry_hash)
    for key in ('weights_sha256', 'manifest_sha256'):
        pinned = param('policy_' + key, '')
        if pinned and pinned != getattr(selection, key):
            raise ValueError('POLICY_CHANGED_AFTER_LAUNCH_' + key.upper())
    return selection
