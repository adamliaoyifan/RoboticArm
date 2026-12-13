"""M2/M3 native collision fixture: a central grasp hits an observed obstacle."""
import copy
import gzip
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import serialize_message,deserialize_message
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.motion.offline_ik import Urdf
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.placement_prior.contracts import Transform
from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.motion_rehearsal import pose

SOURCE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision')


def test_m2_center_collision_offset_preserves_both_end_bindings(tmp_path):
    archived=deserialize_message(gzip.decompress((SOURCE/'certificate_request.cdr.gz').read_bytes()),ValidateRouteV2.Request)
    q=list(archived.legs[1].sample_positions_flat[-6:])
    xml=(SOURCE/'model.urdf').read_text();model=Urdf(xml)
    tool=model.tcp(q,model.path_to('suction_contact_frame'))
    world_box=np.eye(4);world_box[:3,3]=tool[:3,3]-[0.,0.,.1]
    world_container=np.eye(4);world_container[:3,3]=world_box[:3,3]-[0.,0.,.63]
    # Release is a different station. Otherwise the legitimate 50 mm release
    # gap raises the cargo into the pickup-only tool obstacle for every grasp.
    world_container[0,3]-=.3
    # A small observed obstacle at the central tool head. The cargo itself is
    # below it; offsets change the tool pose while the desired box remains fixed.
    obstacle=tool.copy();obstacle[:3,3]-=tool[:3,2]*.035
    typed=Transform(tuple(obstacle[:3,3]),tuple(Rotation.from_matrix(obstacle[:3,:3]).as_quat()))
    scene=copy.deepcopy(archived.load_state_scenes[0]);scene.world.collision_objects=[]
    scene.robot_state.attached_collision_objects=[]
    scene.world.collision_objects=[_box('observed-central-tool-obstacle',[.025]*3,typed,'world')]
    raw=serialize_message(scene);scene_file=tmp_path/'scene.cdr';scene_file.write_bytes(raw)
    geometry=dict(identity='tight-slot-observed-fixture',frame='container_absolute',
        world_from_container=pose(world_container),hull=dict(lower=[-.2,-.15,.53],upper=[.2,.15,1.]),
        supports=[dict(lower=[-.2,-.15,.53],upper=[.2,.15,.53],z_container=.53,observed=True,authority='observed-support')],
        placed=[],blocked=[],hull_planes=[])
    contacts=[]
    for u in [0.,.10,-.10,.15,-.15]:
        shifted=tool.copy();shifted[0,3]+=u
        binding=np.linalg.inv(world_box)@shifted
        contacts.append(dict(offset_box_m=binding[:3,3].tolist(),box_from_tool=pose(binding),
                             collision_dimensions_wdh=[.4,.3,.2],tool_from_collision_box=pose(np.linalg.inv(binding)),
                             observation_id='explicit-observed-control-contact-'+str(u)))
    item=dict(id='control-box',dimensions_wdh=[.4,.3,.2],world_from_pick_box=pose(world_box),contacts=contacts)
    prefix=Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix,tmp_path/'core',urdf=SOURCE/'model.urdf',srdf=SOURCE/'model.srdf') as core:
        query=dict(operation='joint_bindings',scene_cdr_path=str(scene_file),scene_sha256=hashlib.sha256(raw).hexdigest(),
                   model_sha256=core.ready['model_sha256'],observation_identity='observed-slot',geometry=geometry,
                   box=item,seeds=[q])
        result=core.call(query)
        (tmp_path/'control.json').write_text(json.dumps(dict(request=query,result=result),indent=2))
        assert result['attempts'],result
        assert result['attempts'][0]['pick_contact_offset_box_m'][0]==0.
        assert result['attempts'][0]['pick_solutions']==0,result['attempts'][0]
        assert result['solutions'],result
        assert any(abs(s['pick_contact_offset_box_m'][0])>=.1 for s in result['solutions'])
        for solution in result['solutions']:
            assert solution['pick_solutions']>0 and solution['place_solutions']>0
            matching=next(c for c in contacts if c['offset_box_m']==solution['pick_contact_offset_box_m'])
            np.testing.assert_allclose(solution['box_from_tool']['translation'],matching['box_from_tool']['translation'],atol=1e-12,rtol=0.)
            actual=Rotation.from_quat(solution['box_from_tool']['quaternion_xyzw']).as_matrix()
            expected=Rotation.from_quat(matching['box_from_tool']['quaternion_xyzw']).as_matrix()
            np.testing.assert_allclose(actual,expected,atol=1e-12,rtol=0.)
            assert solution['reason']=='BOUND_ENDPOINTS_REQUIRE_FULL_ROUTE_CERTIFICATION'
