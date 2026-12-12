"""Independent Python FK interval proof of the exact certified original knots.

Uses the pinned URDF parser, not the C++ motion adapter. Bernstein derivative
bounds cover the actual quintic, including nonzero velocities at interior knots.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from luggage_planning.motion.offline_ik import Urdf
from .quintic_audit import controls, split


def audit(request,xml,box_from_tool,method='quintic_bernstein_v1'):
    if method not in ('quintic_bernstein_v1','monotone_quintic_v0'):
        raise ValueError('TILT_PROOF_METHOD_UNSUPPORTED')
    legacy=method=='monotone_quintic_v0'
    model=Urdf(xml);path=model.path_to('suction_contact_frame')
    binding=np.eye(4)
    binding[:3,:3]=Rotation.from_quat(box_from_tool['quaternion_xyzw']).as_matrix()
    binding[:3,3]=box_from_tool['translation'];inverse=np.linalg.inv(binding)
    limit=math.radians(10.)
    rows=[]
    for leg in request.legs:
        if not leg.carrying:continue
        maximum=0.;upper=0.;intervals=0;reason='INTERVAL_BOUND_PROVED'
        if len(leg.knots.points)<2:raise ValueError('TILT_KNOTS_MISSING')
        pending=[]
        for left,right in zip(leg.knots.points,leg.knots.points[1:]):
            if legacy:
                if any(v!=0. for point in (left,right) for v in (*point.velocities,*point.accelerations)):
                    raise ValueError('LEGACY_TILT_REQUIRES_STOP_TO_STOP')
                controls(left,right)
                pending.append((np.asarray([left.positions,right.positions]),0))
            else:
                pending.append((controls(left,right),0))
        while pending:
            control,depth=pending.pop();left,right=split(control);intervals+=1
            observed=[]
            for q in [control[0],left[-1],control[-1]]:
                normal=(model.tcp(q,path)@inverse)[:3,2]
                observed.append(math.atan2(math.hypot(normal[0],normal[1]),normal[2]))
            maximum=max(maximum,*observed)
            if maximum>limit:
                reason='CARGO_TILT';break
            derivative=(len(control)-1)*np.diff(control,axis=0)
            bound=max(observed)+float(np.max(np.abs(derivative),axis=0).sum())*.25
            if bound<=limit:
                upper=max(upper,bound);continue
            if depth>=20:
                reason='TILT_INTERVAL_UNPROVEN';break
            pending.extend([(left,depth+1),(right,depth+1)])
        rows.append(dict(edge_id=leg.edge_id,certified=reason=='INTERVAL_BOUND_PROVED',reason=reason,
                         maximum_observed_deg=math.degrees(maximum),upper_deg=math.degrees(upper),intervals=intervals))
    if [row['edge_id'] for row in rows]!=['pick_lift','carry','place_release']:
        raise ValueError('TILT_CARRY_PHASES_MISSING')
    return dict(certified=all(row['certified'] for row in rows),legs=rows,
                tilt_upper_deg=max(row['upper_deg'] for row in rows),
                maximum_observed_deg=max(row['maximum_observed_deg'] for row in rows))
