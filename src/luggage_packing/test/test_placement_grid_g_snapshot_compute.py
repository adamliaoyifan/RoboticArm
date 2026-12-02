"""Production ComputePlacement method -> shared port -> actual Store/generated CDRs."""
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
import runpy
import sys
import time
from types import MethodType, SimpleNamespace

import pytest

# Shared read-boundary fixtures are copied alongside this package in installed
# verification. Production modules still resolve from the selected installation.
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'luggage_perception'/'test'))
from test_grid_g_snapshot_port import Boundary
from test_cargo_operation_source import case, observe, EPOCH
from luggage_mapping.admission import AdmissionGate, ValidityObservation
from luggage_packing.placement_map_inputs import SnapshotServiceCaller


def load_node_module():
    return runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts'/'placement_planner_node.py'))


def fixture(tmp_path, size=.4):
    f=case()
    if size != .4:
        from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
        from luggage_perception.occupancy_map_store import OccupancyMapStore
        f.store=OccupancyMapStore(CargoVolumeMapper((size,)*3,(0.,0.,size/2),0.,.1),clock_ns=lambda:f.clock.now,epoch=EPOCH)
    from luggage_perception.occupancy_map_store import MapUpdate,UpdateKind
    for i in range(2):
        f.clock.now+=1_000_000
        stamp=f.clock.now
        result=f.store.apply_update(MapUpdate(operation_id='observed-%d'%i,
            kind=UpdateKind.INTEGRATE_VIEW,geometry_hash=f.store.mapper.geometry_hash,
            settled=True,schema_version=1,points=[(0.,0.,.15),(.1,0.,.15)],
            origin=(0.,0.,size-.01),stamp_key=(stamp//10**9,stamp%10**9),acquisition_stamp_ns=stamp))
        assert result.accepted
    boundary=Boundary(f,tmp_path)
    params=dict(map_static_environment=False,volume_evidence_source='grid_g',volume_grid_g_cells=True,
        floor_prior_resolution=.1,volume_grid_g_prefix='/cargo_map',volume_max_age_ms=1000,
        volume_service_timeout_s=2.,volume_operation_timeout_s=5.,hull_margin=-1.)
    admission=AdmissionGate()
    admission.observe_validity(ValidityObservation('VALID',EPOCH,f.store.lifecycle.record.generation,
        transition_mono_ns=1,backend='grid_g'))
    descriptor=f.store.mapper.geometry_descriptor
    def create_client(kind,name):
        client=boundary.create_client(kind,name)
        client.wait_for_service=lambda timeout_sec:True
        return client
    node=SimpleNamespace(_validity_backend='grid_g',_admission=admission,
        _geometry_hash=descriptor['geometry_hash'],_inner_size=(size,)*3,
        _hull=SimpleNamespace(descriptor=lambda:descriptor),_placement_snapshot_port=None,
        _placement_snapshot_configuration=None,_frame_scene_revision='scene',_rejected_maps=0,
        _ever_admitted_map=False,create_client=create_client,get_clock=boundary.get_clock,
        get_parameter=lambda key:SimpleNamespace(value=params[key]),
        get_logger=lambda:SimpleNamespace(error=lambda *a:None,info=lambda *a:None),
        _active_surface=lambda:pytest.fail('production snapshot must not read topic/floor prior'))
    cls=load_node_module()['PlacementPlannerNode']
    for name in ('_compute_inputs','_snapshot_compute','_surface_view_from_record','_admit_surface_map'):
        setattr(node,name,MethodType(getattr(cls,name),node))
    return f,boundary,node,params


def candidate(center,size=.05):
    return dict(center_container=center,footprint=[size,size],size=[size]*3)


def test_actual_production_g_uses_complete_source_volume_and_releases(tmp_path):
    f,b,node,_=fixture(tmp_path)
    surface,verify=node._compute_inputs()
    assert verify is not None and verify.error is None
    assert surface['origin_local']==[-.2,-.2]
    assert surface['epoch']==EPOCH and surface['map_revision']==f.store.identity.revision
    assert surface['validity_generation']==f.store.lifecycle.record.generation
    assert node._constraint_margin==.1 and node._ever_admitted_map
    assert f.store._query_registry.resource_summary()['sessions']==0
    # Choose cells from actual owner state; do not manufacture authorization.
    grid=f.store.mapper
    for state in (0,1,2):
        flat=next(i for i,v in enumerate(grid._grid) if v==state and grid._active[i])
        x,y,z=flat%grid.nx,(flat//grid.nx)%grid.ny,flat//(grid.nx*grid.ny)
        point=[-.2+(x+.5)*.1,-.2+(y+.5)*.1,(z+.5)*.1]
        reason=verify(candidate(point))
        assert (reason is None)==(state==1)
        if state==0:assert 'unknown' in reason
        if state==2:assert 'occupied' in reason
    dense=[q for n,q in b.requests if n=='query_cells_dense_v2']
    assert dense and all(q.query.snapshot_token for q in dense)


@pytest.mark.parametrize('fault',['epoch','generation','backend','configuration'])
def test_production_admission_does_not_borrow_current_identity(tmp_path,fault):
    f,b,node,params=fixture(tmp_path)
    if fault=='epoch':
        node._admission.observe_validity(ValidityObservation('VALID','0'*32,100,transition_mono_ns=2,backend='grid_g'))
    elif fault=='generation':
        node._admission.observe_validity(ValidityObservation('VALID',EPOCH,100,transition_mono_ns=2,backend='grid_g'))
    elif fault=='backend':node._validity_backend='observer_o'
    else:params['floor_prior_resolution']=.05
    with pytest.raises((ValueError,RuntimeError)):node._compute_inputs()
    assert not node._ever_admitted_map and f.store._query_registry.resource_summary()['sessions']==0


@pytest.mark.parametrize('fault',['origin','shape','active','status','short_page'])
def test_actual_production_refuses_corrupt_dense_evidence_without_topic_fallback(tmp_path,fault):
    f,b,node,_=fixture(tmp_path)
    def mutate(name,request,response):
        if name!='query_cells_dense_v2':return
        if fault=='origin':response.meta.grid.origin.x+=.001
        elif fault=='shape':response.meta.grid.shape=[8,4,2]
        elif fault=='active':response.active=[]
        elif fault=='status':response.meta.status='SNAPSHOT_EXPIRED'
        elif fault=='short_page':response.states=[]
    b.mutate=mutate
    with pytest.raises(ValueError):node._compute_inputs()
    assert f.store._query_registry.resource_summary()['sessions']==0


def test_production_explicit_surface_only_setting_refuses(tmp_path):
    f,b,node,params=fixture(tmp_path);params['volume_grid_g_cells']=False
    with pytest.raises(ValueError,match='FULL_VOLUME_REQUIRED'):node._compute_inputs()
    assert not b.requests


def test_configuration_cannot_change_under_existing_reader(tmp_path):
    f,b,node,params=fixture(tmp_path);node._compute_inputs();params['volume_max_age_ms']=2000
    with pytest.raises(ValueError,match='RESTART_REQUIRED'):node._compute_inputs()


def test_native_nondivisible_surface_origin_survives_actual_node_adapter(tmp_path):
    _,_,node,_=fixture(tmp_path)
    record=dict(floor_z_container=.53,resolution_m=.02,geometry_hash=node._geometry_hash,
        map_revision=7,origin_xy_container=[-.745,-.985],surface_z_container=[[.53]],
        state=[['free']],confidence=[['sensor']])
    surface=node._surface_view_from_record(record)
    assert surface['origin_local']==[-.745,-.985] and surface['height']==[[0.]]


def test_rpc_timeout_releases_late_actual_acquisition(tmp_path):
    f,b,_,_=fixture(tmp_path)
    from luggage_msgs.srv import GetCargoMapSummaryV2
    client=b.create_client(GetCargoMapSummaryV2,'/cargo_map/get_summary_v2')
    client.wait_for_service=lambda timeout_sec:True
    original=client.call_async
    pending=Future();captured=[]
    client.call_async=lambda request:(captured.append(request) or pending)
    request=GetCargoMapSummaryV2.Request();request.scene_revision='scene'
    request.query.request_id='late';request.query.frame_id='container_link';request.query.use_current=True
    def cleanup(response):
        q=GetCargoMapSummaryV2.Request();q.query.request_id='cleanup';q.query.frame_id='container_link'
        q.query.snapshot_token=response.meta.snapshot_token;q.query.expected_identity=response.meta.identity
        q.query.release_after_query=True
        original(q)
    caller=SnapshotServiceCaller(.002)
    with pytest.raises(TimeoutError):caller(client,request,time.monotonic()+1.,'summary',late_response=cleanup)
    result=b.respond(client,captured[0]);assert result.meta.status=='OK'
    assert f.store._query_registry.resource_summary()['sessions']==1
    pending.set_result(result)
    assert f.store._query_registry.resource_summary()['sessions']==0


def test_inactive_partial_edge_is_not_free_space(tmp_path):
    f,_,node,_=fixture(tmp_path,size=.31)
    _,verify=node._compute_inputs()
    mapper=f.store.mapper
    flat=next(i for i,a in enumerate(mapper._active) if not a)
    x,y,z=flat%mapper.nx,(flat//mapper.nx)%mapper.ny,flat//(mapper.nx*mapper.ny)
    point=[-.155+(x+.5)*.1,-.155+(y+.5)*.1,(z+.5)*.1]
    assert verify(candidate(point,size=.01))=='volume_unknown'


def test_common_conversion_preserves_equivalent_o_native_geometry(tmp_path,monkeypatch):
    import json
    from luggage_mapping import observer
    from luggage_mapping.snapshot import MapSnapshot
    from luggage_mapping.surface import ConfirmedSurface,freeze
    from luggage_msgs.srv import GetCargoMapSummaryV2
    f,b,node,params=fixture(tmp_path)
    g_surface,g_verify=node._compute_inputs()
    snapshot=node._placement_snapshot_port.capture(scene_revision='scene',request_id='comparison',
        expected_epoch=EPOCH,expected_revision=None,deadline=time.monotonic()+5.)
    config=observer.ObserverConfiguration(json.dumps(node._hull.descriptor()).encode(),.1,'c'*64,(4,4,4))
    source=replace(snapshot.source,producer='observer',epoch='7',config_digest=config.config_digest)
    surface=ConfirmedSurface(snapshot.surface.record_json,snapshot.surface.surface_cdr,snapshot.surface.confirmation_json)
    captured=MapSnapshot(source,surface,replace(snapshot.volume,source=source))
    class Port:
        def __init__(self,*args,configuration,**kwargs):self.config=configuration
        def capture(self,**kwargs):return captured
    monkeypatch.setattr(observer.ObserverConfiguration,'load',classmethod(lambda cls,*args:config))
    monkeypatch.setattr(observer,'ObserverSnapshotPort',Port)
    params.update(volume_evidence_source='observer',volume_observer_geometry_file='geometry',
        volume_observer_config_file='config',volume_observer_resolution=0.,volume_observer_prefix='/o')
    node._placement_snapshot_port=None;node._validity_backend='observer_o'
    node._admission=AdmissionGate()
    node._admission.observe_validity(ValidityObservation('VALID','7',source.validity_generation,
        transition_mono_ns=1,backend='observer_o'))
    o_surface,o_verify=node._compute_inputs()
    for key in ('resolution','origin_local','height','state','confidence','map_revision'):
        assert o_surface[key]==g_surface[key]
    assert o_verify.origin==g_verify.origin and o_verify.dimensions==g_verify.dimensions
