"""A native observed map and its read-only display projection."""
from hashlib import sha256
import json
from pathlib import Path

FILES = ('map.checkpoint', 'geometry.yaml', 'observer.yaml', 'scene.yaml', 'surface.npz', 'metadata.json')


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def load_bundle(folder, scene, model=None, *, owner=None, urdf=None, profile=None, self_mask=None,
                legacy_masks=None):
    """Check archive bytes for display. Native restore also supplies the live owner and model."""
    folder = Path(folder)
    if not (folder/'map.checkpoint').is_file():
        raise ValueError('缺少原生 map.checkpoint，历史体素导出只能用于对照')
    expected = {name: value for value, name in
                (line.split(maxsplit=1) for line in (folder/'SHA256SUMS').read_text().splitlines())}
    for name in FILES:
        if digest(folder/name) != expected.get(name):
            raise ValueError('预扫描文件校验失败 ' + name)
    meta = json.loads((folder/'metadata.json').read_text())
    if (meta['schema'] not in ('orin_prescan_v1', 'orin_prescan_v2') or expected['scene.yaml'] != digest(scene)
            or meta['checkpoint_sha256'] != expected['map.checkpoint']
            or (model is not None and model != meta['model_sha256'])):
        raise ValueError('预扫描场景、模型或检查点不匹配')
    if all(item is None for item in (owner, urdf, profile, self_mask)):
        return meta
    if owner is None or not urdf or not model or not self_mask:
        raise ValueError('PRESCAN_OWNER_AND_MODEL_REQUIRED')
    from luggage_mapping.configuration import lidar_dependencies
    current = lidar_dependencies(owner, urdf, profile, self_mask=self_mask)
    identity = meta['identity']
    if (sha256((urdf+self_mask['robot_description_semantic']).encode()).hexdigest() != model
            or current['calibration_sha256'] != meta['calibration_sha256']
            or current['geometry_sha256'] != expected['geometry.yaml']
            or current['observer_sha256'] != expected['observer.yaml']
            or current['geometry_hash'] != identity['geometry_hash']
            or current['config_digest'] != identity['config_digest']
            or not identity['observed_revision'] or identity['clock_domain'] != 'ros'
            or identity['initialization_id'] or identity['verified_empty_sha256']):
        raise ValueError('PRESCAN_OWNER_MISMATCH_REBUILD_FROM_SCANS')
    if meta['schema'] == 'orin_prescan_v1':
        # Older scans lack a mask fingerprint. Only the deployment can supply it.
        expected_mask = (legacy_masks or {}).get(digest(folder/'SHA256SUMS'))
        if current['self_mask_sha256'] != expected_mask:
            raise ValueError('PRESCAN_LEGACY_IDENTITY_UNVERIFIED')
    elif meta.get('lidar_dependencies') != current:
        raise ValueError('PRESCAN_LIDAR_MISMATCH_REBUILD_FROM_SCANS')
    return meta
