from dataclasses import replace
from types import SimpleNamespace
import json
import pytest
from test_joint_operation_observer import configuration, identity, columns_for
from luggage_mapping.observer import assemble_snapshot, declaration_only, lease_age_admitted
from luggage_mapping.source import OperationMapSource, map_source_to_message, map_source_from_message


def test_initial_condition_has_distinct_source_and_not_sensor_freshness(tmp_path):
    config,_,_=configuration(tmp_path)
    source=identity(config)
    source.update(observed_revision=0,last_integrated_stamp_ns=0,initialization_id='empty-session',
                  declared_by='operator',initialization_stamp_ns=10)
    snapshot=assemble_snapshot(config,source,2,columns_for(config,[1]*64),[1]*64,scene_revision='scene',request_id='init')
    record=snapshot.surface.record()
    assert record['time_basis']=='scene' and record['stamp_ns']==10
    assert set(v for row in record['confidence'] for v in row)=={'initial_empty'}
    assert map_source_from_message(map_source_to_message(snapshot.source))==snapshot.source
    lease=SimpleNamespace(identity=SimpleNamespace(**source),age_ns=10**12,stale=False)
    assert lease_age_admitted(lease,1000)
    source.update(observed_revision=1,last_integrated_stamp_ns=20)
    lease.identity=SimpleNamespace(**source)
    assert not lease_age_admitted(lease,1000)
    assert not declaration_only(source)


def test_zero_sensor_counters_need_explicit_initial_provenance(tmp_path):
    config,_,_=configuration(tmp_path)
    fields=dict(scene_revision='scene',content_sha256='a'*64,validity_generation=2,**identity(config))
    fields.update(observed_revision=0,last_integrated_stamp_ns=0)
    with pytest.raises(ValueError):OperationMapSource(**fields)
    fields.update(initialization_id='empty',declared_by='',initialization_stamp_ns=1)
    with pytest.raises(ValueError):OperationMapSource(**fields)


def test_common_placement_uses_initial_free_volume_and_preserves_label(tmp_path):
    from luggage_packing import placement_solver as ps
    config,_,_=configuration(tmp_path)
    source=identity(config)
    source.update(observed_revision=0,last_integrated_stamp_ns=0,initialization_id='session',declared_by='operator',initialization_stamp_ns=10)
    captured=assemble_snapshot(config,source,2,columns_for(config,[1]*64),[1]*64,scene_revision='scene',request_id='init')
    surface=json.loads(captured.surface.confirmation_json)
    evidence=dict(resolution=.1,nx=4,ny=4,nz=4,origin_xy=[-.2,-.2],floor_z=.6,states=[1]*64)
    candidates=ps.generate_candidates(surface,[.1,.1,.1],allowed_yaws=[0.,1.57079632679,3.14159265359,4.71238898038],
        params={'clearance_margin':0.,'same_layer_clearance':0.,'min_clearance_above':0.,'top_n':1000},
        volume_verifier=ps.make_volume_verifier(evidence))
    feasible=[c for c in candidates if c['feasible']]
    assert feasible and all(c['support_source']=='initial_empty' and c.get('volume_verified') for c in feasible)
    refused=ps.generate_candidates(surface,[.1,.1,.1],allowed_yaws=[0.],
        params={'clearance_margin':0.,'same_layer_clearance':0.,'min_clearance_above':0.},
        volume_verifier=lambda c:'volume_unknown')
    assert not any(c['feasible'] for c in refused)


def test_actual_operation_enumerator_consumes_typed_initial_surface(tmp_path):
    from luggage_planning.placement_prior.requests import enumerate_placements
    config,_,_=configuration(tmp_path)
    source=identity(config)
    source.update(observed_revision=0,last_integrated_stamp_ns=0,initialization_id='session',
                  declared_by='operator',initialization_stamp_ns=10)
    captured=assemble_snapshot(config,source,2,columns_for(config,[1]*64),[1]*64,
                              scene_revision='scene',request_id='init')
    placements=enumerate_placements(captured.surface,(.1,.1,.1),8,volume=captured.volume,margin=.02)
    assert placements
    assert all(p.container_from_box.translation[2]==pytest.approx(.65) for p in placements)


def test_zero_extra_vertical_padding_preserves_actual_blocked_voxel_height(tmp_path):
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    from luggage_planning.placement_prior.snapshot import build_private_snapshot
    from luggage_planning.placement_prior.contracts import Transform
    config,_,_=configuration(tmp_path)
    states=[1]*64;states[0]=2;states[1]=0
    captured=assemble_snapshot(config,identity(config),2,columns_for(config,states),states,
                              scene_revision='scene',request_id='map')
    result=build_private_snapshot(captured.surface,PlanningScene(),'model',
        Transform((0.,0.,0.),(0.,0.,0.,1.)),collision_margin_m=.02,
        vertical_collision_margin_m=0.,volume=captured.volume)
    scene=deserialize_message(result.scene_cdr,PlanningScene)
    # Adjacent blocked cells may coalesce. Verify their occupied extent and
    # exact vertical bounds rather than the converter's object partition.
    bounds=[]
    for obstacle in scene.world.collision_objects:
        dimensions=obstacle.primitives[0].dimensions
        position=obstacle.primitive_poses[0].position
        centre=(position.x,position.y,position.z)
        low=tuple(c-d/2 for c,d in zip(centre,dimensions))
        high=tuple(c+d/2 for c,d in zip(centre,dimensions))
        assert low[2]==pytest.approx(.6) and high[2]==pytest.approx(.7)
        bounds.append((low,high))
    assert bounds
    assert tuple(min(b[0][i] for b in bounds) for i in range(3))==pytest.approx((-.22,-.22,.6))
    assert tuple(max(b[1][i] for b in bounds) for i in range(3))==pytest.approx((.02,-.08,.7))
    for centre in ((-.15,-.15,.65),(-.05,-.15,.65)):
        assert any(all(lo<=c<=hi for c,lo,hi in zip(centre,low,high)) for low,high in bounds)
