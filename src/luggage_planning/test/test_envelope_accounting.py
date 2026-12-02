"""Independent dense support checks and retained identity controls."""
from dataclasses import replace
from itertools import product
import json
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
from luggage_description.payload_geometry.envelope_accounting import envelope_accounting, family_bounds


def fixture(tilt=.03):
    geometry = freeze_geometry((.5,.3,.2), (.18,-.09,-.1),
        tuple(Rotation.from_euler('xyz',(tilt,.02,.1)).as_quat()),
        EnvelopeLimits(5.,(.1,.1,.1),(.002,.003),.005))
    authority = PlacedGeometry(carried_geometry(geometry,object_id='cargo',measurement_id='measured'),
        'container_link',(.3,-.2,.65),tuple(Rotation.from_euler('xyz',(.1,-.1,.8)).as_quat()))
    return geometry,authority


@pytest.mark.parametrize('yaw',[0.,5.,100.,180.])
@pytest.mark.parametrize('target_rotation',[(0.,0.,0.),(.4,.6,.7),(1.4,-.8,2.)])
def test_directional_bounds_contain_dense_uncertainty_and_are_tight(yaw,target_rotation):
    attachment,_ = fixture()
    limits=replace(attachment.conservative.limits,yaw_half_range_deg=yaw)
    target=Rotation.from_euler('xyz',target_rotation)
    offset=np.array((.12,-.15,.7))
    bounds=family_bounds(attachment,limits,frame_from_tool_translation=tuple(offset),
                         frame_from_tool_quaternion=tuple(target.as_quat()))
    half=np.array(attachment.measured_dimensions_wdh)*np.array((.55,.55,.6))
    corners=Rotation.from_quat(attachment.t_tool_box_quaternion_xyzw).apply(
        np.array(list(product(*[(-v,v) for v in half]))))+attachment.t_tool_box_translation
    angles=np.radians(np.linspace(-yaw,yaw,4001))
    points=np.broadcast_to(corners,(len(angles),8,3)).copy()
    points[:,:,0]=np.cos(angles[:,None])*corners[:,0]-np.sin(angles[:,None])*corners[:,1]
    points[:,:,1]=np.sin(angles[:,None])*corners[:,0]+np.cos(angles[:,None])*corners[:,1]
    errors=np.array(list(product((-.002,.002),(-.003,.003),(-.005,.005))))
    cloud=target.apply((points[:,:,None,:]+errors).reshape(-1,3))+offset
    assert np.all(cloud.min(axis=0)>=np.array(bounds['low'])-1e-12)
    assert np.all(cloud.max(axis=0)<=np.array(bounds['high'])+1e-12)
    assert np.max(cloud.min(axis=0)-bounds['low'])<1e-6
    assert np.max(np.array(bounds['high'])-cloud.max(axis=0))<1e-6


def test_accounting_telescopes_and_release_never_reinflates():
    attachment,authority=fixture()
    records=[]
    for phase in ('carried','release_pending','placed_retained'):
        if phase!='carried':authority=replace(authority,geometry=authority.geometry.retain_after_release(phase))
        result=envelope_accounting(attachment,authority);records.append(result)
        assert result['execution_authorized'] is False
        assert result['height_growth_mode']=='both_sides_unqualified_contact'
        stages=result['stages']
        for side in ('low','high'):
            total=sum(np.array(s['outward_'+side+'_m']) for s in stages[1:])
            delta=np.array(stages[-1]['bounds'][side])-stages[0]['bounds'][side]
            assert np.allclose(total,delta if side=='high' else -delta,atol=1e-12,rtol=0)
            assert all(min(s['outward_'+side+'_m'])>=-1e-12 for s in stages[1:])
    assert records[0]['stages']==records[1]['stages']==records[2]['stages']
    assert len({r['authority_digest'] for r in records})==3


def test_accounting_refuses_unrelated_or_private_inflated_shape():
    attachment,authority=fixture()
    changed=replace(authority,geometry=replace(authority.geometry,collision_dimensions_wdh=(1.,1.,1.)))
    with pytest.raises(ValueError,match='AUTHORITY_MISMATCH'):envelope_accounting(attachment,changed)
    with pytest.raises(ValueError,match='PHASE_REQUIRED'):
        envelope_accounting(attachment,replace(authority,geometry=replace(authority.geometry,
            phase='settled',qualification_id='proof')))


@pytest.mark.parametrize('sign',[-1,1])
def test_parallel_one_sided_growth_has_no_near_face_allowance(sign):
    attachment=freeze_geometry((.5,.3,.2),(0.,0.,sign*.1),(0.,0.,0.,1.),
        EnvelopeLimits(0.,(.1,.1,.1),(0.,0.),.005))
    bounds=family_bounds(attachment,attachment.conservative.limits,
        frame_from_tool_translation=(0.,0.,0.),frame_from_tool_quaternion=(0.,0.,0.,1.))
    assert bounds['high' if sign<0 else 'low'][2]==pytest.approx(0.,abs=1e-14)
    assert bounds['low' if sign<0 else 'high'][2]==pytest.approx(sign*.225,abs=1e-14)


def test_release_records_actual_authority_after_blocking_publication(monkeypatch):
    from luggage_planning.joint_operation import cargo_transition
    from luggage_planning.placement_prior.contracts import Transform
    attachment,authority=fixture()
    calls=[]
    ports=SimpleNamespace(geometry=attachment,
        plan=SimpleNamespace(plan_digest='plan',identity=SimpleNamespace(observation_id='measurement')),
        container=Transform((1.,2.,3.),(0.,0.,0.,1.)),
        released_target=Transform((1.3,1.8,3.65),authority.nominal_quaternion_xyzw),
        record=lambda name,data:calls.append((name,json.loads(data))))
    monkeypatch.setattr(cargo_transition,'_publish',lambda p,a,prev:calls.append(('published',a)))
    cargo_transition.publish_pending_release(ports)
    assert [c[0] for c in calls]==['published','cargo_envelope_accounting.json']
    ledger=calls[1][1]
    assert ledger['attachment_digest']==attachment.digest()
    assert ledger['authority_digest']==ports.cargo_authority.geometry.digest()
    assert ledger['frame_id']=='container_link'
    assert ledger['authority']['nominal_translation']==pytest.approx((.3,-.2,.65))
