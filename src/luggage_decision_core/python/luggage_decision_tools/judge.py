"""Shadow acceptance policy. A PASS is evidence evaluation, never execution authority."""
import math
from .evidence import read_cdr, sha256


def evaluate(observation):
    failures = []
    required = ['status', 'elapsed_s', 'tilt_upper_deg', 'raw_tool_arm_minimum_m',
                'native_six_leg', 'raw_certificate_bound', 'identity_bound',
                'capture_complete', 'unique_box', 'previous_cargo_unchanged',
                'support_valid', 'tilt_interval_verified', 'sample_dt_ns', 'closure_error_s']
    failures.extend('MISSING:'+name for name in required if name not in observation)
    if failures:
        return dict(verdict='BLOCKED', reasons=failures)
    if observation['status'] != 'PLAN_READY':
        failures.append('NO_CERTIFIED_PLAN')
    for key, reason in [('native_six_leg','NATIVE_SIX_LEG'),('raw_certificate_bound','RAW_CERTIFICATE_BINDING'),
                        ('identity_bound','IDENTITY'),('capture_complete','CAPTURE_INCOMPLETE'),
                        ('unique_box','DUPLICATE_BOX'),('previous_cargo_unchanged','PREVIOUS_CARGO_MODIFIED'),
                        ('support_valid','SUPPORT'),('tilt_interval_verified','TILT_INTERVAL_UNPROVEN')]:
        if observation[key] is not True:
            failures.append(reason)
    for key, lower, upper, reason in [('elapsed_s',0.,10.,'END_TO_END_DEADLINE'),
            ('tilt_upper_deg',0.,10.,'CARGO_TILT'),
            ('raw_tool_arm_minimum_m',0.,math.inf,'RAW_TOOL_ARM_COLLISION'),
            ('sample_dt_ns',0.,1e7,'SAMPLE_GAP'),
            ('closure_error_s',-1e-6,1e-6,'TIME_CLOSURE')]:
        value=observation[key]
        if type(value) not in (int,float) or not math.isfinite(value) or not lower<=value<=upper:
            failures.append(reason)
    return dict(verdict='BLOCKED' if failures else 'PASS',reasons=failures,
                preferred_target_met=observation['elapsed_s']<=5.)


def certificate_facts(folder, manifest):
    """Decode preserved original boundary bytes, never reserialize to hash them."""
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    inventory=manifest['payload_inventory'];result=manifest['result']
    request_raw=read_cdr(folder,inventory['request.cdr'])
    response_raw=read_cdr(folder,inventory['response.cdr'])
    request=deserialize_message(request_raw,ValidateRouteV2.Request)
    response=deserialize_message(response_raw,ValidateRouteV2.Response)
    edges=['align','pick_contact','pick_lift','carry','place_release','place_retreat']
    gaps=[]
    for leg in request.legs:
        if (leg.n_samples<2 or len(leg.knots.points)<2 or len(leg.sample_times_ns)!=leg.n_samples
                or len(leg.sample_positions_flat)!=6*leg.n_samples
                or leg.joint_names!=['elfin_joint'+str(i) for i in range(1,7)]
                or any(not math.isfinite(x) for x in [*leg.sample_times_ns,*leg.sample_positions_flat])):
            raise ValueError('NATIVE_SAMPLE_COUNT_MISMATCH')
        current=[b-a for a,b in zip(leg.sample_times_ns,leg.sample_times_ns[1:])]
        if leg.sample_times_ns[0]!=0. or min(current)<=0.:
            raise ValueError('NATIVE_SAMPLE_TIME_ORDER')
        gaps.extend(current)
    expected_phases=[0,0,1,1,1,2]
    expected_carry=[False,False,True,True,True,False]
    complete=(len(request.load_state_scenes)==3 and len(request.legs)==6 and len(response.leg_results)==6
        and [x.load_state_index for x in request.legs]==expected_phases
        and [x.carrying for x in request.legs]==expected_carry
        and all(r.valid and not r.reason and not r.contacts and r.edge_id==leg.edge_id
            and r.n_samples==leg.n_samples and r.first_invalid_sample==leg.n_samples
            and len(r.min_distance_m)==leg.n_samples
            for leg,r in zip(request.legs,response.leg_results)))
    return dict(raw_certificate_bound=sha256(request_raw+response_raw)==result['certificate_id'],
                native_six_leg=response.result==0 and response.all_valid and complete
                    and [x.edge_id for x in request.legs]==edges,
                identity_bound=request.request_id==response.request_id and request.scene_digest==response.scene_digest
                    and request.route_digest==response.route_digest and response.model_sha256==result['model_sha256'],
                sample_dt_ns=max(gaps,default=math.inf))
