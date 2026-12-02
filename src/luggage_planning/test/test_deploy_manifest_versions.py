"""Current manifests need no graphs; old manifests retain strict byte checks."""
from copy import deepcopy
import hashlib
import pytest
from luggage_description.deploy_manifest import validate_deploy_manifest, DEPLOY_SEMANTICS


def fixture(tmp_path, version):
    def entry(name):
        (tmp_path/name).write_bytes(name.encode())
        return dict(package='fixture', path=name, sha256=hashlib.sha256(name.encode()).hexdigest())
    urdf=entry('urdf');urdf.update(md5=hashlib.md5(b'urdf').hexdigest(),joint_names=[f'j{i}' for i in range(6)])
    atlas=dict(basename='empty',npz=entry('npz'),meta=entry('meta'))
    if version==1:
        atlas['graph']=dict(entry('graph'),graph_id='old',digest='legacy-digest')
    manifest=dict(schema=f'luggage.deploy_manifest/{version}',generated={},scene=entry('scene'),
        geometry={},urdf=urdf,srdf=entry('srdf'),planning=dict(group='elfin_arm',tool_link='suction_contact_frame'),
        semantics=dict(DEPLOY_SEMANTICS),payload_envelopes=[],atlas=[atlas])
    return manifest,lambda package,path: str(tmp_path/path)


@pytest.mark.parametrize('version',[1,2])
def test_schema_accepts_its_recorded_assets(tmp_path,version):
    manifest,resolve=fixture(tmp_path,version)
    assert validate_deploy_manifest(manifest,resolve)==manifest


@pytest.mark.parametrize('asset',['scene','urdf','srdf','npz','meta'])
@pytest.mark.parametrize('version',[1,2])
def test_physical_asset_drift_still_rejects(tmp_path,asset,version):
    manifest,resolve=fixture(tmp_path,version)
    (tmp_path/asset).write_bytes(b'changed')
    with pytest.raises(ValueError): validate_deploy_manifest(manifest,resolve)


def test_v1_missing_or_changed_graph_is_not_silently_migrated(tmp_path):
    manifest,resolve=fixture(tmp_path,1)
    missing=deepcopy(manifest);del missing['atlas'][0]['graph']
    with pytest.raises(ValueError): validate_deploy_manifest(missing,resolve)
    (tmp_path/'graph').write_bytes(b'changed')
    with pytest.raises(ValueError): validate_deploy_manifest(manifest,resolve)


def test_v2_forbids_hidden_graph_dependency(tmp_path):
    manifest,resolve=fixture(tmp_path,2)
    manifest['atlas'][0]['graph']={}
    with pytest.raises(ValueError): validate_deploy_manifest(manifest,resolve)
