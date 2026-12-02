"""Proposal assets bind exact source geometry; final native geometry is unchanged."""
import json,hashlib,xml.etree.ElementTree as ET
import pytest
from moveit_msgs.msg import PlanningScene
from test_postprocess_optimizer_adapters import simple_model
from luggage_planning.trajectory_postprocess.scene_bridge import tesseract_scene,export_scene
from luggage_planning.trajectory_postprocess.proposal_decomposition import read_assets


def asset_fixture(tmp_path):
    data=b'ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nelement face 4\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n0.1 0 0\n0 0.1 0\n0 0 0.1\n3 0 2 1\n3 0 1 3\n3 0 3 2\n3 1 2 3\n'
    source=tmp_path/'source.ply';source.write_bytes(data)
    part=tmp_path/'part.ply';part.write_bytes(data);digest=hashlib.sha256(data).hexdigest()
    manifest=dict(schema=1,role='proposal_only',meshes=[dict(link_name='link1',collision_index=0,source_sha256=digest,parts=[dict(file='part.ply',sha256=digest)]*2)])
    path=tmp_path/'manifest.json';path.write_text(json.dumps(manifest))
    robot,semantic=simple_model();xml=ET.fromstring(robot);link=xml.find("link[@name='link1']")
    collision=ET.SubElement(link,'collision');ET.SubElement(collision,'origin',xyz='.01 .02 .03')
    ET.SubElement(ET.SubElement(collision,'geometry'),'mesh',filename=str(source),scale='2 2 2')
    return ET.tostring(xml,encoding='unicode'),semantic,path,manifest


def test_decomposition_source_and_pose_are_preserved(tmp_path):
    robot,semantic,path,_=asset_fixture(tmp_path)
    converted,_,_=export_scene(robot,semantic,PlanningScene(),tmp_path,robot_mesh_policy='convex',decomposition_manifest=str(path))
    collisions=ET.fromstring(converted).findall("link[@name='link1']/collision")
    assert len(collisions)==2
    assert all(c.find('origin').attrib['xyz']=='.01 .02 .03' for c in collisions)
    assert all(c.find('geometry/convex_mesh').attrib['scale']=='2 2 2' for c in collisions)
    retained=tesseract_scene(robot,semantic,PlanningScene(),tmp_path,robot_mesh_policy='convex',decomposition_manifest=str(path))
    graph=retained[0].getSceneGraph();link=graph.getLink('link1')
    assert len(link.collision)==2 and all(c.geometry.getType()==8 for c in link.collision)


@pytest.mark.parametrize('failure',['part_hash','source_hash','unknown_link','role','conflict'])
def test_invalid_decomposition_rejects_before_proposal(tmp_path,failure):
    robot,semantic,path,manifest=asset_fixture(tmp_path)
    if failure=='part_hash':manifest['meshes'][0]['parts'][0]['sha256']='0'*64
    if failure=='source_hash':manifest['meshes'][0]['source_sha256']='0'*64
    if failure=='unknown_link':manifest['meshes'][0]['link_name']='unknown'
    if failure=='role':manifest['role']='execution_geometry'
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError,match='DECOMPOSITION_'):
        export_scene(robot,semantic,PlanningScene(),tmp_path,robot_mesh_policy='convex',decomposition_manifest=str(path),exact_robot_links=('link1',) if failure=='conflict' else ())


def test_decomposition_evidence_is_complete_and_external_paths_refused(tmp_path):
    _,_,path,manifest=asset_fixture(tmp_path)
    _,_,evidence=read_assets(path)
    assert len(evidence)==3 and evidence[0][0]=='manifest.json'
    manifest['meshes'][0]['parts'][0]['file']=str(tmp_path/'part.ply')
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError,match='ASSET_PATH'):read_assets(path)


def test_bad_asset_bytes_are_retained_before_hash_refusal(tmp_path):
    _,_,path,_=asset_fixture(tmp_path)
    (tmp_path/'part.ply').write_bytes(b'corrupt')
    evidence=[]
    with pytest.raises(ValueError,match='ASSET_HASH'):
        read_assets(path,recorder=lambda name,data:evidence.append((name,data)))
    assert evidence[0][0]=='manifest.json' and evidence[-1]==('part.ply',b'corrupt')


def test_worker_assets_are_isolated_from_later_source_edits(tmp_path):
    from luggage_planning.trajectory_postprocess.proposal_decomposition import snapshot_assets
    robot, semantic, original, _ = asset_fixture(tmp_path)
    records = []
    frozen = snapshot_assets(original, tmp_path / 'snapshot',
        recorder=lambda name, data: records.append((name, data)))
    original.write_text('{}')
    (tmp_path / 'part.ply').write_bytes(b'changed after recording')
    _, _, captured = read_assets(frozen)
    assert captured == records
    assert frozen != original
    retained = tesseract_scene(robot, semantic, PlanningScene(), tmp_path,
        robot_mesh_policy='convex', decomposition_manifest=str(frozen))
    graph = retained[0].getSceneGraph()
    assert len(graph.getLink('link1').collision) == 2
    with pytest.raises(ValueError, match='SCHEMA_REQUIRED'):
        read_assets(original)


def test_native_adapter_passes_captured_assets_to_child(tmp_path, monkeypatch):
    import time
    from pathlib import Path
    from luggage_planning.trajectory_postprocess import native_worker
    from luggage_planning.trajectory_postprocess.optimizer_settings import OptimizerSettings
    robot, semantic, original, _ = asset_fixture(tmp_path)
    original_bytes = original.read_bytes()
    executable = tmp_path / 'compute_only_stub'
    executable.write_text('stub')
    observed = []

    class Child:
        returncode = 0

        def __init__(self, command, **kwargs):
            settings = OptimizerSettings.deserialize(command[-1])
            assert Path(settings.decomposition_manifest) != original
            original.write_text('{}')
            (tmp_path / 'part.ply').write_bytes(b'changed before child read')
            _, _, captured = read_assets(settings.decomposition_manifest)
            observed.extend(captured)
            Path(command[6]).write_bytes(b'proposal')

        def poll(self):
            return self.returncode

    monkeypatch.setattr(native_worker.subprocess, 'Popen', Child)
    worker = native_worker.NativePostprocessWorker(executable,
        scratch_directory=tmp_path, recorder=lambda *args: None, backend='drake',
        optimizer_settings=OptimizerSettings(decomposition_manifest=str(original)))
    frozen = native_worker.FrozenPostprocessInput(robot, semantic, b'scene',
        (b'constraints',), b'seed', (), .2, .2)
    assert worker.generate(frozen, deadline=time.monotonic()+5,
                           cancelled=lambda: False) == b'proposal'
    assert observed[0] == ('manifest.json', original_bytes)
