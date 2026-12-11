"""Independent replay consumer of an immutable per-box certificate bundle."""
import json
from pathlib import Path
import time
import numpy as np
from .evidence import atomic_bytes,atomic_json,read_cdr,sha256
from .judge import certificate_facts,evaluate
from .core_client import CoreClient
from .tilt_audit import audit as tilt_audit


def verify_selected_binding(request,record,xml):
    """A valid arbitrary route cannot stand in for the claimed pick and placement."""
    from scipy.spatial.transform import Rotation
    from luggage_planning.motion.offline_ik import Urdf
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.joint_operation.scenes import validate_phase_payloads
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
    from rclpy.serialization import deserialize_message
    from moveit_msgs.msg import PlanningScene
    def matrix(value):
        out=np.eye(4);out[:3,3]=value['translation'];out[:3,:3]=Rotation.from_quat(value['quaternion_xyzw']).as_matrix();return out
    def typed(value):return Transform(tuple(value[:3,3]),tuple(Rotation.from_matrix(value[:3,:3]).as_quat()))
    selected=record['selected'];item=record['input_box'];binding=matrix(selected['box_from_tool'])
    pick=matrix(item['world_from_pick_box'])
    settled=matrix(record['world_from_container'])@matrix(selected['placement']['container_from_box'])
    if record['box_id']!=item['id'] or selected['placement']['box_id']!=item['id']:
        raise ValueError('SELECTED_BOX_ID_MISMATCH')
    if not np.allclose((binding@np.r_[selected['contact_point_tool_m'],1.])[:3],selected['pick_contact_offset_box_m'],atol=1e-10,rtol=0.):
        raise ValueError('CONTACT_OFFSET_BINDING_MISMATCH')
    inverse=np.linalg.inv(binding)
    geometry=freeze_geometry(item['dimensions_wdh'],tuple(inverse[:3,3]),tuple(Rotation.from_matrix(inverse[:3,:3]).as_quat()),
                             load_attachment_geometry_policy(record['envelope_policy_file']))
    validate_phase_payloads(request.load_state_scenes,pickup_object_id=item['pickup_object_id'],geometry=geometry,
                            world_from_pick_box=typed(pick),world_from_settled_box=typed(settled))
    source=Path(record['source_scene']['path']).read_bytes()
    if sha256(source)!=record['source_scene']['sha256']:raise ValueError('SOURCE_SCENE_SHA_MISMATCH')
    original=deserialize_message(source,PlanningScene)
    unchanged=lambda scene:{obj.id:obj for obj in scene.world.collision_objects if obj.id!=item['pickup_object_id']}
    for phase in request.load_state_scenes:
        if unchanged(phase)!=unchanged(original) or phase.fixed_frame_transforms!=original.fixed_frame_transforms:
            raise ValueError('PREVIOUS_WORLD_OR_TRANSFORM_MODIFIED')
    model=Urdf(xml);path=model.path_to('suction_contact_frame')
    for index,target in [(1,pick@binding),(4,settled@binding)]:
        if index==4:
            target=target.copy();target[:3,3]+=.05*matrix(record['world_from_container'])[:3,2]
        actual=model.tcp(request.legs[index].knots.points[-1].positions,path)
        if (np.linalg.norm(actual[:3,3]-target[:3,3])>.002 or
            Rotation.from_matrix(actual[:3,:3].T@target[:3,:3]).magnitude()>.02):
            raise ValueError('CLAIMED_ENDPOINT_FK_MISMATCH')
    return True


def interpolation_matches(request):
    for leg in request.legs:
        points=leg.knots.points;times=[p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in points]
        if len(points)<2 or times[0]!=0 or any(b<=a for a,b in zip(times,times[1:])):
            raise ValueError('KNOT_TIME_ORDER')
        if leg.sample_times_ns[-1]!=times[-1]:raise ValueError('INCOMPLETE_KNOT_COVERAGE')
        cursor=0
        for index,t in enumerate(leg.sample_times_ns):
            while cursor+2<len(points) and t>times[cursor+1]:cursor+=1
            a,b=points[cursor],points[cursor+1]
            if (len(a.positions)!=6 or len(b.positions)!=6 or
                any(len(v)!=6 or any(x!=0. for x in v) for p in [a,b] for v in [p.velocities,p.accelerations])):
                raise ValueError('UNSUPPORTED_CONTROLLER_INTERPOLATION')
            fraction=(t-times[cursor])/(times[cursor+1]-times[cursor])
            if not 0.<=fraction<=1.:raise ValueError('SAMPLE_OUTSIDE_KNOT_INTERVAL')
            blend=10*fraction**3-15*fraction**4+6*fraction**5
            expected=np.asarray(a.positions)+blend*(np.asarray(b.positions)-a.positions)
            actual=leg.sample_positions_flat[6*index:6*index+6]
            if not np.allclose(expected,actual,atol=1e-10,rtol=0.):raise ValueError('CONTROLLER_SAMPLE_MISMATCH')
        for knot,t in zip(points,times):
            hits=[i for i,sample in enumerate(leg.sample_times_ns) if sample==t]
            if len(hits)!=1 or not np.allclose(leg.sample_positions_flat[hits[0]*6:hits[0]*6+6],knot.positions,atol=1e-12,rtol=0.):
                raise ValueError('KNOT_SAMPLE_MISSING')
    return True


def audit_unit(folder,evidence,candidate_prefix,baseline_prefix):
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    folder=Path(folder);evidence=Path(evidence)
    manifest=json.loads((folder/'manifest.json').read_text());record=manifest['result']
    observation=dict(record['observation']);observation.update(certificate_facts(folder,manifest))
    from .completion import observed_completion
    observed_completion(folder,record,observation)
    preliminary=evaluate(observation)
    if preliminary['verdict']!='PASS':return preliminary
    resources=record['model_resources'];xml=Path(resources['urdf']).read_bytes();srdf=Path(resources['srdf']).read_bytes()
    if (sha256(xml)!=resources['urdf_sha256'] or sha256(srdf)!=resources['srdf_sha256'] or
            sha256(xml+srdf)!=record['model_sha256']):raise ValueError('MODEL_RESOURCE_SHA_MISMATCH')
    native=Path(baseline_prefix)/'luggage_planning/lib/luggage_planning/validate_route_node'
    if sha256(native.read_bytes())!=record['native_executable_sha256']:raise ValueError('PINNED_NATIVE_SHA_MISMATCH')
    raw=read_cdr(folder,manifest['payload_inventory']['request.cdr'])
    request=deserialize_message(raw,ValidateRouteV2.Request)
    interpolation_matches(request)
    if 'selected' in record:
        verify_selected_binding(request,record,xml.decode())
    elif not record.get('scope','').startswith('motion fixture'):
        raise ValueError('SELECTED_BINDING_MISSING')
    tilt=tilt_audit(request,xml.decode(),record['box_from_tool'])
    atomic_json(evidence/'independent_tilt.json',tilt)
    if not tilt['certified']:return dict(verdict='BLOCKED',reasons=['INDEPENDENT_TILT_AUDIT'])
    if abs(tilt['tilt_upper_deg']-observation['tilt_upper_deg'])>1e-7:
        return dict(verdict='BLOCKED',reasons=['TILT_CLAIM_MISMATCH'])
    path=evidence/'audit_request.cdr';atomic_bytes(path,raw)
    began=time.monotonic()
    with CoreClient(candidate_prefix,evidence/'distance_auditor',urdf=resources['urdf'],srdf=resources['srdf']) as core:
        result=core.call(dict(operation='audit_route',request_path=str(path),request_sha256=sha256(raw)),
                         deadline=time.monotonic()+120.)
    atomic_json(evidence/'independent_distance.json',result)
    if not result.get('valid'):return dict(verdict='BLOCKED',reasons=['INDEPENDENT_RAW_TOOL_ARM_AUDIT'])
    mismatch=(result['raw_minimum_m']+1e-9<observation['raw_tool_arm_minimum_m']
              if record.get('distance_evidence_kind')=='raw_signed_lower_bound'
              else abs(result['raw_minimum_m']-observation['raw_tool_arm_minimum_m'])>1e-9)
    if mismatch:
        return dict(verdict='BLOCKED',reasons=['RAW_DISTANCE_CLAIM_MISMATCH'])
    return dict(preliminary,offline_audit_s=time.monotonic()-began,independent_tilt=True,
                independent_raw_distance=True,controller_samples_verified=True)
