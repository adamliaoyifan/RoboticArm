"""Real loader controls for relocation and changed dependencies, without motion."""
from dataclasses import asdict
import hashlib
import json
from types import SimpleNamespace

import pytest
import yaml

from test_atlas_proposals import artifact
from luggage_description.atlas_model_identity import atlas_model_identity
from luggage_planning.atlas.proposals import AtlasQualification, artifact_digest
from luggage_planning.joint_operation.atlas import load_operation_atlas
from luggage_planning.joint_operation.atlas_activation import activation_status, require_activation
from luggage_planning.joint_operation.atlas_configuration import preflight_atlas
from luggage_planning.joint_operation.atlas_qualification import migrate_qualification, raw_model_sha256
from luggage_planning.placement_prior.contracts import Transform


@pytest.fixture
def qualified(tmp_path):
    def resources(prefix):
        def resolve(package, path):
            return prefix/package/'share'/package/path
        mesh = resolve('tool', 'meshes/panel.stl')
        mesh.parent.mkdir(parents=True)
        mesh.write_bytes(b'fixture-geometry')
        return resolve

    resolve_a,resolve_b=resources(tmp_path/'a'),resources(tmp_path/'b')
    urdf = (
        '<robot name="fixture"><link name="tool"><collision><geometry>'
        '<mesh filename="package://tool/meshes/panel.stl" scale="1 1 1"/></geometry></collision></link>'
        '<joint name="joint" type="revolute"><origin xyz="0 0 0"/><limit lower="-3" upper="3"/></joint>'
        '<joint name="mount" type="fixed"><origin xyz="0 0 0"/></joint>'
        '<ros2_control name="fixture" type="system"><hardware>'
        '<plugin>mock_components/GenericSystem</plugin></hardware></ros2_control>'
        '<initial_joint value="0"/></robot>')
    srdf='<robot name="fixture"><group name="arm"/><disable_collisions link1="a" link2="b"/><end_effector name="panel"/></robot>'
    scene=tmp_path/'scene.yaml'
    scene.write_text(yaml.safe_dump(dict(world_frame='world',static_transforms=[dict(
        parent='world',child='container_link',translation=[0.,0.,0.],rotation_rpy=[0.,0.,0.])])))
    scene_hash=hashlib.md5(scene.read_bytes()).hexdigest()
    urdf_hash=hashlib.md5(urdf.encode()).hexdigest()
    def metadata(meta):
        for block in ('dependencies','contract'):
            meta[block].update(scene_tf_hash=scene_hash,urdf_hash=urdf_hash)
        meta['contract']['scene_revision']=scene_hash
    _,_,npz,meta=artifact(tmp_path,meta_mutate=metadata)
    fields=yaml.safe_load(meta.read_text())['contract']
    q=AtlasQualification(artifact_digest(npz.read_bytes(),meta.read_bytes()),scene_hash,urdf_hash,
        fields['geometry_hash'],fields['payload_hash'],'fixture-source-only')
    old=tmp_path/'operation_atlas_qualification.json'
    old.write_text(json.dumps(dict(qualification=asdict(q),model_sha256=raw_model_sha256(urdf,srdf),scene_revision=scene_hash)))
    (tmp_path/'robot_description.xml').write_text(urdf)
    (tmp_path/'robot_description_semantic.xml').write_text(srdf)
    new=tmp_path/'operation_atlas_qualification_v2.json'
    record=migrate_qualification(npz,meta,old,scene_path=scene,resolve=resolve_a,validation_id='fixture-offline-migration')
    new.write_text(json.dumps(record))
    return SimpleNamespace(npz=npz,meta=meta,old=old,new=new,record=record,
        urdf=urdf,srdf=srdf,resolve_a=resolve_a,resolve_b=resolve_b,scene=scene,revision=scene_hash)


def load(q, *, urdf=None, srdf=None, receipt=None, resolve=None):
    urdf=q.urdf if urdf is None else urdf
    srdf=q.srdf if srdf is None else srdf
    return load_operation_atlas(q.npz,q.meta,receipt or q.new,q.scene,robot_description=urdf,
        robot_description_semantic=srdf,model_sha256=raw_model_sha256(urdf,srdf),
        scene_revision=q.revision,world_from_container=Transform((0.,0.,0.),(0.,0.,0.,1.)),
        resolve_resource=q.resolve_b if resolve is None else resolve)


def test_c1_original_prefix_and_v1_load(qualified):
    assert load(qualified, receipt=qualified.old, resolve=qualified.resolve_a).atlas is not None


def test_c2_two_prefixes_preserve_mesh_identity_and_exact_xml(qualified):
    q = qualified
    source = atlas_model_identity(q.urdf, q.srdf, q.resolve_a)
    assert source == atlas_model_identity(q.urdf, q.srdf, q.resolve_b)
    assert source['resources'] == [dict(package='tool', path='meshes/panel.stl',
                                        sha256=hashlib.sha256(b'fixture-geometry').hexdigest())]
    assert load(q, resolve=q.resolve_a).atlas is not None
    assert load(q, resolve=q.resolve_b).atlas is not None
    changed = q.urdf + '\n'
    assert raw_model_sha256(q.urdf, q.srdf) != raw_model_sha256(changed, q.srdf)
    with pytest.raises(ValueError, match='ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH'):
        load(q, urdf=changed)


def test_c3_external_plugin_parameters_refuse(qualified):
    q = qualified
    plugin = '<plugin name="fixture"><parameters>package://tool/config/params.yaml</parameters></plugin>'
    urdf = q.urdf.replace('</robot>', plugin + '</robot>')
    with pytest.raises(ValueError, match='ATLAS_PARAMETER_REFERENCE_UNSUPPORTED'):
        load(q, urdf=urdf)


@pytest.mark.parametrize('variant',['missing','unrecognized'])
def test_c4_resource_failures_refuse(qualified,variant):
    q = qualified
    if variant == 'missing':
        q.resolve_b('tool', 'meshes/panel.stl').unlink()
        with pytest.raises(FileNotFoundError):
            load(q)
    else:
        with pytest.raises(ValueError, match='ATLAS_RESOURCE_REFERENCE_INVALID'):
            load(q, urdf=q.urdf.replace('meshes/panel.stl', 'meshes/../panel.stl'))


@pytest.mark.parametrize('old,new',[
    ('lower="-3"','lower="-2"'),  # C5
    ('xyz="0 0 0"','xyz="0 0 0.01"'),  # C6 origin
    ('name="mount" type="fixed"><origin xyz="0 0 0"',
     'name="mount" type="fixed"><origin xyz="0 0.01 0"'),  # C6 mount calibration
    ('<mesh filename=', '<box size="1 1 1"/><mesh filename='),  # C7 shape
    ('scale="1 1 1"','scale="1 1 2"'),  # C7 scale
    ('mock_components/GenericSystem','other-plugin'),
    ('initial_joint value="0"','initial_joint value="0.1"'),  # C9 initial state
])
def test_c5_c6_c7_c9_physical_model_changes_refuse(qualified,old,new):
    q=qualified
    with pytest.raises(ValueError, match='ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH'):
        load(q, urdf=q.urdf.replace(old, new))


def test_c7_same_uri_changed_mesh_content_refuses(qualified):
    q = qualified
    q.resolve_b('tool', 'meshes/panel.stl').write_bytes(b'changed-geometry')
    assert load(q, resolve=q.resolve_a).atlas is not None
    with pytest.raises(ValueError, match='ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH'):
        load(q, resolve=q.resolve_b)


@pytest.mark.parametrize('old,new',[('name="arm"','name="other_arm"'),
    ('link2="b"','link2="c"'),('name="panel"','name="other_tool"')])
def test_c8_srdf_changes_refuse(qualified,old,new):
    with pytest.raises(ValueError,match='RUNTIME_MODEL_IDENTITY_MISMATCH'):
        load(qualified,srdf=qualified.srdf.replace(old,new))


@pytest.mark.parametrize('name',['npz','meta'])
def test_c10_source_artifact_changes_refuse(qualified,name):
    q=qualified;p=getattr(q,name);p.write_bytes(p.read_bytes()+b'changed')
    with pytest.raises(ValueError,match='ATLAS_ARTIFACT_MISMATCH'):load(q)


@pytest.mark.parametrize('variant',['scene','payload'])
def test_c11_scene_and_payload_dependency_changes_refuse(qualified,variant):
    q=qualified
    if variant=='scene':q.scene.write_text(q.scene.read_text()+'# different scene bytes\n')
    else:
        q.record['qualification']['payload_hash']='different-payload'
        q.new.write_text(json.dumps(q.record))
    with pytest.raises(ValueError):load(q)


def test_c12_v1_never_automatically_migrates_or_rewrites(qualified):
    q=qualified;before=q.old.read_bytes()
    with pytest.raises(ValueError, match='reviewed runtime identity mismatch'):
        load(q, urdf=q.urdf + '\n', receipt=q.old)
    assert q.old.read_bytes()==before


@pytest.mark.parametrize('variant',['schema','unknown_reference'])
def test_c13_unknown_identity_rules_refuse(qualified,variant):
    q = qualified
    if variant == 'schema':
        q.record['schema'] = 'unknown'
        q.new.write_text(json.dumps(q.record))
        with pytest.raises(ValueError, match='ATLAS_QUALIFICATION_SCHEMA_UNSUPPORTED'):
            load(q)
    else:
        with pytest.raises(ValueError, match='ATLAS_MESH_REFERENCE_UNSUPPORTED'):
            load(q, urdf=q.urdf.replace('package://tool/meshes/panel.stl', 'file:///unreviewed/panel.stl'))


def test_c14_current_native_certificate_still_requires_raw_model(qualified):
    from test_joint_operation_certification import fixture
    from luggage_planning.joint_operation.certification import _valid_response
    q = qualified
    identity = atlas_model_identity(q.urdf, q.srdf, q.resolve_b)
    assert identity == q.record['atlas_model_identity']
    request, response = fixture()
    response.model_sha256 = raw_model_sha256(q.urdf, q.srdf)
    assert _valid_response(response, request, response.model_sha256) == ''
    for foreign in (identity['sha256'], raw_model_sha256(q.urdf + '\n', q.srdf)):
        assert _valid_response(response, request, foreign) == 'CERTIFICATION_IDENTITY_MISMATCH'


def preflight(q,mode):
    # v1 can qualify this exact source prefix without a resource resolver.
    q.new.unlink(missing_ok=True)
    return preflight_atlas((str(q.npz),str(q.meta)),q.scene,mode=mode,urdf=q.urdf,srdf=q.srdf,
        scene_revision=q.revision,world_from_container=Transform((0.,0.,0.),(0.,0.,0.,1.)))


def test_a1_required_qualified_reader_must_be_wired(qualified):
    q=qualified;pf=preflight(q,'required');reader=load(q,receipt=q.old)
    router=SimpleNamespace(atlas=reader);hints=SimpleNamespace(reader=reader)
    status=activation_status('required',reader,router,hints,model_sha256=raw_model_sha256(q.urdf,q.srdf),reason='')
    assert pf['qualified'] and status['active']
    assert require_activation(status,expected_mode='required',model_sha256=status['runtime_model_sha256'],
                              artifact_sha256=pf['artifact_sha256'])==status


@pytest.mark.parametrize('variant',['missing','corrupt'])
def test_a2_a3_required_failure_precedes_any_preparation(qualified,variant):
    q=qualified
    if variant=='missing':q.old.unlink()
    else:q.meta.write_bytes(q.meta.read_bytes()+b'changed')
    with pytest.raises(ValueError,match='ATLAS_REQUIRED_PREFLIGHT_FAILED'):preflight(q,'required')


def test_a4_optional_refusal_has_explicit_fallback(qualified):
    q=qualified;q.old.unlink()
    status=preflight(q,'optional')
    assert status['qualified'] is False and status['status'].startswith('ATLAS_REFUSED_ONLINE_IK:')


def test_a5_disabled_does_not_load_files(qualified):
    q=qualified;q.npz.unlink()
    status=preflight(q,'disabled')
    assert status['status']=='ATLAS_DISABLED' and not status['qualified'] and not status['parameters']


def test_a6_launch_match_with_disconnected_actual_consumer_refuses(qualified):
    q=qualified;assert preflight(q,'required')['qualified']
    reader=load(q,receipt=q.old)
    with pytest.raises(ValueError,match='ATLAS_REQUIRED_NOT_ACTIVE'):
        activation_status('required',reader,SimpleNamespace(atlas=None),SimpleNamespace(reader=reader),
                          model_sha256=raw_model_sha256(q.urdf,q.srdf),reason='router disconnected')
