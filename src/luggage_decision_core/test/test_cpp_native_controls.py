"""Installed native scene/IK ownership controls against frozen P0-A resources."""
import copy
import gzip
import hashlib
import json
from pathlib import Path
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from luggage_msgs.srv import ValidateRouteV2
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import CollisionObject
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools.core_client import CoreClient

GEN2=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen2')
SOURCE=GEN2/'g2r/inputs03_seed0/self_collision'


@pytest.fixture
def native(tmp_path):
    request=deserialize_message(gzip.decompress((SOURCE/'certificate_request.cdr.gz').read_bytes()),ValidateRouteV2.Request)
    prefix=Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix,tmp_path/'core',urdf=SOURCE/'model.urdf',srdf=SOURCE/'model.srdf') as core:
        yield core,request,tmp_path


def acquire(native, scene, label, q=None, observation='observed-fixture', **extra):
    core,request,folder=native
    raw=serialize_message(scene);path=folder/(label+'.cdr');path.write_bytes(raw)
    q=list(request.legs[0].sample_positions_flat[:6]) if q is None else q
    message=dict(operation='scene',scene_cdr_path=str(path),scene_sha256=hashlib.sha256(raw).hexdigest(),
                 model_sha256=core.ready['model_sha256'],observation_identity=observation,q=q,margin_m=0.)
    message.update(extra)
    result=core.call(message)
    (folder/(label+'.json')).write_text(json.dumps(dict(request=message,response=result),indent=2))
    return result,message


def test_m6_exact_scene_reuse_alias_replacement_and_full_rebuild(native):
    core,request,folder=native
    scene=copy.deepcopy(request.load_state_scenes[0])
    first,message=acquire(native,scene,'original')
    original_message=copy.deepcopy(message)
    assert first['status']!='INPUT_INVALID',first
    second=core.call(message)
    assert second['cache_hit'] and second['scene_identity']==first['scene_identity']
    mutations=[]
    world=copy.deepcopy(scene);world.world.collision_objects=world.world.collision_objects[:-1];mutations.append(('world',world))
    explicit=copy.deepcopy(scene);acm=explicit.allowed_collision_matrix
    # An irrelevant non-tool pair still changes cache identity.
    acm.entry_values[0].enabled[0]=not acm.entry_values[0].enabled[0];mutations.append(('explicit',explicit))
    default=copy.deepcopy(scene);default.allowed_collision_matrix.default_entry_names.append('fixture_unused')
    default.allowed_collision_matrix.default_entry_values.append(False);mutations.append(('default',default))
    tf=copy.deepcopy(scene);transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='fixture_tf'
    transform.transform.rotation.w=1.;transform.transform.translation.x=.01;tf.fixed_frame_transforms.append(transform);mutations.append(('tf',tf))
    attached=copy.deepcopy(request.load_state_scenes[1]);mutations.append(('attached',attached))
    for label,changed in mutations:
        result,message=acquire(native,changed,label)
        assert result['status']!='INPUT_INVALID',result
        assert not result['cache_hit'] and result['scene_identity']!=first['scene_identity']
        # Rebuild in a fresh process must produce the same acceptance and distance.
        with CoreClient(Path(get_package_prefix('luggage_decision_core')).parent,folder/(label+'_rebuilt'),
                        urdf=SOURCE/'model.urdf',srdf=SOURCE/'model.srdf') as fresh:
            rebuilt=fresh.call(message)
        assert rebuilt['valid']==result['valid']
        assert rebuilt['tool_arm_raw_minimum_m']==pytest.approx(result['tool_arm_raw_minimum_m'])
    # Caller mutation did not alias the retained exact bytes; reacquire original is well-defined.
    # Reuse original raw bytes: ROS CDR padding is not a canonical serialization.
    again=core.call(original_message)
    assert again['scene_identity']==first['scene_identity']
    changed,_=acquire(native,scene,'observation_change',observation='next-observation')
    assert changed['scene_identity']!=again['scene_identity'] and not changed['cache_hit']


@pytest.mark.parametrize('kind',['explicit','default_tool','default_arm','wire_sha','model_sha'])
def test_m6_m9_tamper_and_acm_fail_closed(native,kind):
    core,request,_=native
    scene=copy.deepcopy(request.load_state_scenes[0]);acm=scene.allowed_collision_matrix
    extra={}
    if kind=='explicit':
        a=acm.entry_names.index('suction_panel');b=acm.entry_names.index('elfin_link3')
        acm.entry_values[a].enabled[b]=acm.entry_values[b].enabled[a]=True
    elif kind.startswith('default'):
        acm.default_entry_names.append('suction_panel' if kind=='default_tool' else 'elfin_link3')
        acm.default_entry_values.append(True)
    elif kind=='wire_sha': extra['scene_sha256']='0'*64
    elif kind=='model_sha': extra['model_sha256']='0'*64
    result,_=acquire(native,scene,kind,**extra)
    assert result['status']=='INPUT_INVALID',result
    assert ('TOOL_ARM_ACM_EXEMPTION_FORBIDDEN' if kind in ['explicit','default_tool','default_arm']
            else 'SCENE_IDENTITY_MISMATCH') in result['reason']


def test_m5_exact_seed_and_raw_winding_repeatable(native):
    core,request,_=native
    # Search the frozen certified states only for a safe control seed, never a new planning answer.
    scene=copy.deepcopy(request.load_state_scenes[0]);scene.world.collision_objects=[]
    acquire(native,scene,'empty_world')
    selected=None
    for leg in request.legs:
        for index in range(0,int(leg.n_samples),max(1,int(leg.n_samples)//8)):
            q=list(leg.sample_positions_flat[index*6:index*6+6])
            if core.call(dict(operation='scene',q=q,margin_m=.002))['valid']:
                selected=q;break
        if selected is not None:break
    assert selected is not None
    target=core.call(dict(operation='fk',q=selected))['world_from_tool']
    query=dict(operation='ik',target=target,seeds=[selected])
    first=core.call(query);second=core.call(query)
    assert first['solutions']==second['solutions']==[selected]
    assert first['iterations']==second['iterations']==1
    winding=None
    import math
    for joint in range(6):
        for delta in [-2*math.pi,2*math.pi]:
            candidate=selected.copy();candidate[joint]+=delta
            value=core.call(dict(operation='scene',q=candidate,margin_m=.002))
            if value.get('valid'):
                winding=candidate;break
        if winding is not None:break
    assert winding is not None
    alternatives=core.call(dict(query,seeds=[selected,winding]))
    assert alternatives['solutions']==[selected,winding]
    # A numeric attempt at an impossible far target does not invalidate the next request.
    far=copy.deepcopy(target);far['translation'][0]+=100.
    assert core.call(dict(operation='ik',target=far,seeds=[selected]))['solutions']==[]
    assert core.call(query)['solutions']==[selected]


def test_m5_world_jacobian_matches_finite_fk_difference(native):
    import numpy as np
    from scipy.spatial.transform import Rotation
    core,request,_=native
    q=list(request.legs[1].sample_positions_flat[-6:])
    pose=core.call(dict(operation='fk',q=q))['world_from_tool']
    jacobian=np.asarray(core.call(dict(operation='jacobian',q=q))['world_jacobian'])
    numeric=np.zeros((6,6));step=1e-7
    for joint in range(6):
        changed=q.copy();changed[joint]+=step
        shifted=core.call(dict(operation='fk',q=changed))['world_from_tool']
        numeric[:3,joint]=(np.asarray(shifted['translation'])-pose['translation'])/step
        delta=Rotation.from_quat(shifted['quaternion_xyzw'])*Rotation.from_quat(pose['quaternion_xyzw']).inv()
        numeric[3:,joint]=delta.as_rotvec()/step
    np.testing.assert_allclose(jacobian,numeric,atol=2e-7,rtol=2e-7)


def test_m9_bounded_signed_distance_matches_exact_safety_predicate(native):
    core,request,folder=native
    scene=copy.deepcopy(request.load_state_scenes[0]);scene.world.collision_objects=[]
    scene.robot_state.attached_collision_objects=[]
    acquire(native,scene,'raw_distance_predicate')
    controls=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt01/wp_m2/safety_controls/g1r/c1_collision_results.json')
    witnesses=json.loads(controls.read_text())['units']
    cases=[('healthy',list(request.legs[1].sample_positions_flat[-6:]))]
    cases.extend((w['tool'],w['source_witness']['q']) for w in witnesses)
    rows=[]
    for name,q in cases:
        exact=core.call(dict(operation='scene',q=q,margin_m=.002,exact_distance=True))
        bounded=core.call(dict(operation='scene',q=q,margin_m=.002,exact_distance=False))
        assert exact['valid']==bounded['valid']
        assert bounded['tool_arm_raw_minimum_m']<=exact['tool_arm_raw_minimum_m']+1e-10
        if name=='healthy':assert bounded['valid'] and bounded['tool_arm_raw_minimum_m']>=.002
        else:assert not bounded['valid'] and bounded['tool_arm_raw_minimum_m']<0.
        rows.append(dict(name=name,exact=exact,bounded=bounded))
    (folder/'bounded_signed_distance.json').write_text(json.dumps(rows,indent=2))


def test_release_distance_checks_each_grip_and_preserves_heading(native):
    core, _, _ = native
    world = dict(translation=[-.441 - 1.659, .6, .001], quaternion_xyzw=[0., 0., 1., 0.])
    patch = dict(lower=[-.125, -.125, .53], upper=[.375, .125, .53],
                 observed=True, authority='test', z_container=.53)
    geometry = dict(identity='distance-case', frame='container_absolute', world_from_container=world,
                    hull=dict(lower=patch['lower'], upper=[.375, .125, 2.01]),
                    supports=[patch], placed=[], blocked=[], hull_planes=[])
    contacts = [dict(offset_box_m=[u, 0., .125], observation_id=str(u),
                     box_from_tool=dict(translation=[u, 0., .125], quaternion_xyzw=[1., 0., 0., 0.]))
                for u in (0., -.125, .125)]
    item = dict(id='test', dimensions_wdh=[.5, .25, .25],
                world_from_pick_box=world, contacts=contacts)

    def placements():
        rows = core.call(dict(operation='placements', scene=geometry, box=item))['placements']
        return {row['directed_yaw_deg']: [b['pick_contact_offset_box_m'][0] for b in row['bindings']]
                for row in rows}

    assert placements() == {0: [-.125], 180: [.125]}
    world['translation'][0] -= .4
    assert placements() == {}
    world['translation'][0] += 1.
    assert placements() == {0: [0., -.125, .125], 180: [0., -.125, .125]}
