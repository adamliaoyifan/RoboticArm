"""Independent Python FK interval proof of the exact certified original knots.

Uses the pinned URDF parser, not the C++ motion adapter. The bound is on the
monotone scalar progress of each stop-to-stop quintic joint interval.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from luggage_planning.motion.offline_ik import Urdf


def audit(request,xml,box_from_tool):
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
            # This independent proof covers the current synthesis interpolation.
            # A future nonzero endpoint derivative must supply a different bound.
            if any(v!=0. for point in [left,right] for v in [*point.velocities,*point.accelerations]):
                raise ValueError('TILT_INTERPOLATION_UNSUPPORTED')
            pending.append((np.asarray(left.positions),np.asarray(right.positions),0))
        while pending:
            a,b,depth=pending.pop();middle=(a+b)*.5;intervals+=1
            observed=[]
            for q in [a,middle,b]:
                normal=(model.tcp(q,path)@inverse)[:3,2]
                observed.append(math.atan2(math.hypot(normal[0],normal[1]),normal[2]))
            maximum=max(maximum,*observed)
            if maximum>limit:
                reason='CARGO_TILT';break
            bound=max(observed)+float(np.abs(b-a).sum())*.25
            if bound<=limit:
                upper=max(upper,bound);continue
            if depth>=20:
                reason='TILT_INTERVAL_UNPROVEN';break
            pending.extend([(a,middle,depth+1),(middle,b,depth+1)])
        rows.append(dict(edge_id=leg.edge_id,certified=reason=='INTERVAL_BOUND_PROVED',reason=reason,
                         maximum_observed_deg=math.degrees(maximum),upper_deg=math.degrees(upper),intervals=intervals))
    if [row['edge_id'] for row in rows]!=['pick_lift','carry','place_release']:
        raise ValueError('TILT_CARRY_PHASES_MISSING')
    return dict(certified=all(row['certified'] for row in rows),legs=rows,
                tilt_upper_deg=max(row['upper_deg'] for row in rows),
                maximum_observed_deg=max(row['maximum_observed_deg'] for row in rows))
