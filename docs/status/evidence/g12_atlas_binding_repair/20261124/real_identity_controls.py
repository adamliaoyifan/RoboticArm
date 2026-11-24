"""C1-C13 variants on the real archived S20 atlas and expanded runtime model."""
import copy,json,re,shutil,time
from pathlib import Path
from luggage_planning.joint_operation.atlas import load_operation_atlas
from luggage_planning.joint_operation.atlas_qualification import raw_model_sha256
from luggage_description.atlas_model_identity import atlas_model_identity
from carry_replay_inputs import BASE,NEW,PREFIX,load_inputs,sha

def main():
    folder=BASE/'real_identity02';folder.mkdir(exist_ok=False);records=[]
    data=load_inputs();runtime=BASE/'installed_consumer03/runtime'
    xml=(runtime/'robot.urdf').read_text();srdf=(runtime/'robot.srdf').read_text()
    manifest=json.loads((runtime/'launch.json').read_text());scene=Path(manifest['resolved']['scene_tf_config'])
    root=NEW/'luggage_planning/share/luggage_planning/data/reachability_atlas_deploy_update_gazebo'
    npz=root/'s20_container_collision_aware.npz';meta=root/'s20_container_collision_aware.yaml';v2=root/'operation_atlas_qualification_v2.json';v1=root/'operation_atlas_qualification.json'
    source_xml=(root/'robot_description.xml').read_text();source_srdf=(root/'robot_description_semantic.xml').read_text()
    def resolve(pkg,rel):return NEW/pkg/'share'/pkg/rel
    def load(urdf=xml,semantic=srdf,receipt=v2,arrays=npz,metadata=meta,scene_revision=manifest['scene_revision'],resolver=resolve):
        return load_operation_atlas(arrays,metadata,receipt,scene,robot_description=urdf,robot_description_semantic=semantic,
            model_sha256=raw_model_sha256(urdf,semantic),scene_revision=scene_revision,world_from_container=data.units[0].candidate.scenes.carry.world_from_container,resolve_resource=resolver)
    def run(name,action,expected=None):
        began=time.monotonic()
        try:
            reader=action()
            if expected is not None:raise AssertionError('EXPECTED_REFUSAL:'+name)
            assert reader.atlas is not None
            actual='QUALIFIED'
        except (ValueError,FileNotFoundError) as error:
            if expected is None or expected not in str(error):raise
            actual=type(error).__name__+':'+str(error)
        records.append(dict(id=name,passed=True,expected=expected or 'QUALIFIED',actual=actual,elapsed_s=time.monotonic()-began))
        with (folder/'controls.jsonl').open('a') as stream:stream.write(json.dumps(records[-1])+'\n')
    def changed(pattern,value,text=xml):
        result,count=re.subn(pattern,value,text,count=1,flags=re.S);assert count==1 and result!=text,pattern
        return result
    def text_case(name,urdf=xml,semantic=srdf,expected='ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH'):
        (folder/(name+'.urdf')).write_text(urdf);(folder/(name+'.srdf')).write_text(semantic)
        run(name,lambda:load(urdf,semantic),expected)
    run('C1-source-v1-positive',lambda:load(source_xml,source_srdf,receipt=v1))
    run('C2-archive-prefix',lambda:load(data.xml,data.srdf,resolver=lambda pkg,rel:PREFIX/pkg/'share'/pkg/rel))
    run('C2-new-expanded-prefix',load)
    old_id=atlas_model_identity(data.xml,data.srdf,lambda pkg,rel:PREFIX/pkg/'share'/pkg/rel)
    new_id=atlas_model_identity(xml,srdf,resolve)
    assert old_id==new_id and raw_model_sha256(data.xml,data.srdf)!=raw_model_sha256(xml,srdf)
    controller='config/elfin_controllers_sim.yaml'
    control_path=folder/'alternate/elfin_control/share/elfin_control'/controller;control_path.parent.mkdir(parents=True)
    original_controller=resolve('elfin_control',controller)
    control_path.write_bytes(original_controller.read_bytes()+b'\n# changed actual content\n')
    alternate=xml.replace(str(original_controller),str(control_path));assert alternate!=xml
    def alternate_resolver(pkg,rel):return control_path if (pkg,rel)==('elfin_control',controller) else resolve(pkg,rel)
    run('C3-controller-content',lambda:load(alternate,resolver=alternate_resolver),'ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH')
    missing=folder/'missing/elfin_control/share/elfin_control'/controller
    run('C4-missing-file',lambda:load(xml.replace(str(original_controller),str(missing)),resolver=lambda pkg,rel:missing if (pkg,rel)==('elfin_control',controller) else resolve(pkg,rel)),'No such file or directory')
    text_case('C4-unsupported-reference',xml.replace(str(original_controller),'relative_controller.yaml'),expected='ATLAS_PARAMETER_REFERENCE_UNSUPPORTED')
    text_case('C5-joint-limit',changed(r'(<limit[^>]*lower=")[^"]+',r'\g<1>-6.0'))
    joint=re.search(r'(<joint[^>]*name="elfin_joint1".*?</joint>)',xml,re.S).group(1)
    changed_joint=changed(r'(<origin[^>]*xyz=")[^"]+',r'\g<1>0.001 0 0',joint)
    text_case('C6-joint-origin',xml.replace(joint,changed_joint,1))
    text_case('C6-tool-calibration',changed(r'(<joint[^>]*name="[^"]*camera[^"]*".*?<origin[^>]*xyz=")[^"]+',r'\g<1>0.002 0 0'))
    text_case('C7-tool-shape',changed(r'(<collision>.*?<box size=")[^"]+',r'\g<1>0.101 0.102 0.103'))
    text_case('C7-mesh-scale',changed(r'(<mesh[^>]*scale=")[^"]+',r'\g<1>0.002 0.001 0.001'))
    mesh_record=next(r for r in new_id['resources'] if r['package']!='elfin_control')
    mesh_path=folder/'changed_mesh.stl';mesh_path.write_bytes(resolve(mesh_record['package'],mesh_record['path']).read_bytes()+b'\n')
    run('C7-mesh-content',lambda:load(resolver=lambda pkg,rel:mesh_path if (pkg,rel)==(mesh_record['package'],mesh_record['path']) else resolve(pkg,rel)),'ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH')
    text_case('C8-srdf-group',semantic=srdf.replace('<group name="elfin_arm">','<group name="different_group">',1))
    text_case('C8-srdf-acm',semantic=changed(r'(disable_collisions[^>]*reason=")[^"]+',r'\g<1>Changed',srdf))
    text_case('C8-srdf-tool',semantic=srdf.replace('</robot>','<end_effector name="changed_tool" parent_link="suction_contact_frame" group="elfin_arm"/></robot>'))
    text_case('C9-plugin-type',xml.replace('ign_ros2_control-system','different_control-system',1),expected='ATLAS_PARAMETER_REFERENCE_UNSUPPORTED')
    text_case('C9-initial-joints',changed(r'(<param name="initial_value">)[^<]+',r'\g<1>0.123'))
    arrays=folder/'changed.npz';arrays.write_bytes(npz.read_bytes()+b'changed')
    run('C10-npz',lambda:load(arrays=arrays),'ATLAS_ARTIFACT_MISMATCH')
    metadata=folder/'changed.yaml';metadata.write_bytes(meta.read_bytes()+b'\n# changed\n')
    run('C10-yaml',lambda:load(metadata=metadata),'ATLAS_ARTIFACT_MISMATCH')
    run('C11-scene',lambda:load(scene_revision='changed-scene'),'atlas reviewed runtime identity mismatch')
    # Copy the immutable source lineage for receipt-only negative controls.
    receipt_dir=folder/'receipts';receipt_dir.mkdir()
    for name in ('robot_description.xml','robot_description_semantic.xml','operation_atlas_qualification.json'):
        shutil.copyfile(root/name,receipt_dir/name)
    record=json.loads(v2.read_text());record['qualification']['payload_hash']='0'*32
    receipt=receipt_dir/'payload.json';receipt.write_text(json.dumps(record))
    run('C11-source-payload-qualification',lambda:load(receipt=receipt),'ATLAS_SOURCE_QUALIFICATION_CHANGED')
    before=sha(v1.read_bytes());run('C12-v1-remains-strict',lambda:load(receipt=v1),'atlas reviewed runtime identity mismatch');assert sha(v1.read_bytes())==before
    record=json.loads(v2.read_text());record['schema']='unknown';receipt=receipt_dir/'schema.json';receipt.write_text(json.dumps(record))
    run('C13-schema',lambda:load(receipt=receipt),'ATLAS_QUALIFICATION_SCHEMA_UNSUPPORTED')
    text_case('C13-reference-rule',xml.replace('<parameters>','<parameters unreviewed="true">',1),expected='ATLAS_PARAMETER_REFERENCE_UNSUPPORTED')
    output=dict(passed=True,scope='C1-C13 real archived and current expanded S20 models, original qualified NPZ/YAML; C14 remains separately exercised through certification regression.',controls=records,
        raw_archive_sha256=raw_model_sha256(data.xml,data.srdf),raw_current_sha256=raw_model_sha256(xml,srdf),atlas_model_identity=new_id,
        source_v1_sha256_before=before,source_v1_sha256_after=sha(v1.read_bytes()),native_calls=0)
    with (folder/'summary.json').open('x') as f:json.dump(output,f,indent=2)
    print(json.dumps(dict(passed=True,controls=len(records),atlas_model_identity=new_id['sha256'])))
if __name__=='__main__':main()
