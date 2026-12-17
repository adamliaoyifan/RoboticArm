"""Profile changes must preserve every dependency of a native Livox map."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from shutil import copyfile

import numpy as np
import pytest

from luggage_description.sensor_extrinsics import coarse_preview, recorded_profile
from luggage_mapping.composition import self_mask_node_kwargs
from luggage_mapping.configuration import lidar_dependencies, owner_configuration
from luggage_mapping.prescan import FILES, digest, load_bundle

SRC = Path(__file__).resolve().parents[2]
SCENE = SRC/'luggage_description/config/scene_tf_site_20261210.yaml'
XML = '''<robot>
  <joint type="fixed"><parent link="elfin_end_link"/><child link="camera_link"/></joint>
  <joint type="fixed"><parent link="elfin_end_link"/><child link="livox_frame"/>
    <origin xyz="0 .2 0" rpy=".1 0 .5"/>
  </joint>
</robot>'''
SEMANTIC = '<robot name="S20"/>'
MODEL = sha256((XML+SEMANTIC).encode()).hexdigest()


def write_manifest(folder, meta):
    (folder/'metadata.json').write_text(json.dumps(meta))
    (folder/'SHA256SUMS').write_text(''.join(f'{digest(folder/name)}  {name}\n' for name in FILES))


@pytest.fixture
def archive(tmp_path):
    owner = owner_configuration(backend='observer', scene=str(SCENE), artifact_root=tmp_path,
        observer_config=SRC/'uld_occ_observer/config/observer.yaml')
    profile = recorded_profile(XML, np.eye(4), 'a'*64, np.eye(3))
    deps = lidar_dependencies(owner, XML, profile)
    mask = self_mask_node_kwargs(use_sim_time=False, robot_description=XML,
        robot_description_semantic=SEMANTIC, structure_geometry_hash=deps['geometry_hash'])['parameters'][0]
    copyfile(SCENE, tmp_path/'scene.yaml')
    copyfile(owner.geometry_file, tmp_path/'geometry.yaml')
    copyfile(owner.observer_config_file, tmp_path/'observer.yaml')
    (tmp_path/'map.checkpoint').write_bytes(b'native')
    (tmp_path/'surface.npz').write_bytes(b'display only')
    meta = dict(schema='orin_prescan_v2', checkpoint_sha256=digest(tmp_path/'map.checkpoint'),
        model_sha256=MODEL, calibration_sha256=deps['calibration_sha256'], lidar_dependencies=deps,
        identity=dict(config_digest=deps['config_digest'], geometry_hash=deps['geometry_hash'],
                      observed_revision=2, initialization_id='', clock_domain='ros', verified_empty_sha256=''))
    write_manifest(tmp_path, meta)
    return dict(folder=tmp_path, scene=SCENE, model=MODEL, profile=profile, owner=owner,
                urdf=XML, self_mask=mask)


def test_only_camera_changes(archive):
    original = load_bundle(**archive)
    archive['profile'] = coarse_preview(archive['profile'], np.eye(3), [.01, 0, .02], .98)
    assert load_bundle(**archive) == original
    assert original['lidar_dependencies']['xyz_m'] == [0., .2, 0.]
    (archive['folder']/'map.checkpoint').unlink()
    with pytest.raises(ValueError, match='map.checkpoint'):
        load_bundle(**archive)


@pytest.mark.parametrize('source,reason', [
    (XML.replace('.2 0', '.21 0'), 'LIDAR_EXTRINSICS_CHANGED'),
    (XML.replace('<robot>', '<robot name="changed_mount">'), 'SENSOR_MOUNT_MODEL_MISMATCH'),
])
def test_profile_must_match_the_physical_chain(archive, source, reason):
    archive['profile'] = recorded_profile(source, np.eye(4), 'a'*64, np.eye(3))
    with pytest.raises(ValueError, match=reason):
        load_bundle(**archive)


@pytest.mark.parametrize('file', ['geometry_file', 'observer_config_file'])
def test_owner_bytes_must_match(archive, file):
    owner = archive['owner']
    replacement = archive['folder']/file
    replacement.write_bytes(Path(getattr(owner, file)).read_bytes()+b'\n')
    archive['owner'] = replace(owner, **{file: str(replacement)})
    with pytest.raises(ValueError, match='PRESCAN_OWNER_MISMATCH'):
        load_bundle(**archive)


def test_self_mask_and_mount_must_match(archive):
    mask = archive['self_mask']
    mask['self_mask_padding_m'] += .001
    with pytest.raises(ValueError, match='PRESCAN_LIDAR_MISMATCH'):
        load_bundle(**archive)
    mask['robot_description_semantic'] += ' '
    with pytest.raises(ValueError, match='PRESCAN_OWNER_MISMATCH'):
        load_bundle(**archive)


def test_unverified_legacy_or_incomplete_owner_cannot_restore(archive):
    meta = load_bundle(**archive)
    meta['schema'] = 'orin_prescan_v1'
    del meta['lidar_dependencies']
    write_manifest(archive['folder'], meta)
    with pytest.raises(ValueError, match='PRESCAN_LEGACY_IDENTITY_UNVERIFIED'):
        load_bundle(**archive)
    mask = lidar_dependencies(archive['owner'], XML)['self_mask_sha256']
    legacy = {digest(archive['folder']/'SHA256SUMS'): mask}
    assert load_bundle(**archive, legacy_masks=legacy)['schema'] == 'orin_prescan_v1'
    with pytest.raises(ValueError, match='PRESCAN_LEGACY_IDENTITY_UNVERIFIED'):
        load_bundle(**archive, legacy_masks={'other': mask})
    del archive['owner']
    with pytest.raises(ValueError, match='PRESCAN_OWNER_AND_MODEL_REQUIRED'):
        load_bundle(**archive)
