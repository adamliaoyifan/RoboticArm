"""Production Prepare capture over real G Store/query callbacks and wire data.

Analytical measured rays qualify the map interface, never sensor accuracy or
robot motion. O's actual native service/Prepare witness is a separate ROS gate.
"""
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from luggage_mapping.observer import ObserverSnapshotPort
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.occupancy_map_store import OccupancyMapStore,MapUpdate,UpdateKind
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from test_grid_g_snapshot_port import Boundary,assert_released
from test_cargo_operation_source import observe
from test_joint_operation_observer import configuration


@pytest.fixture
def g_case(tmp_path,request):
    root=Path(os.environ.get('PREPARATION_MAP_EVIDENCE',str(tmp_path)))
    directory=root/hashlib.sha256(request.node.nodeid.encode()).hexdigest()[:12]
    directory.mkdir(parents=True,exist_ok=False)
    clock=SimpleNamespace(now=12_000_000_000)
    mapper=CargoVolumeMapper((.4,.4,.4),(0.,0.,.2),0.,.05)
    f=SimpleNamespace(clock=clock,store=OccupancyMapStore(mapper,clock_ns=lambda:clock.now,
        epoch='00000000000000000000000000000072'))
    f.directory=directory;f.port=None;f.boundary=None
    f.scene=dict(container=dict(inner=dict(length=.4,width=.4,floor_z=0.,ceiling_z=.4)))
    f.parameters={'cargo_map_resolution_m':'0.05'}
    (directory/'input.json').write_text(json.dumps(dict(scene=f.scene,parameters=f.parameters,
        points_container=[(0.,0.,.15),(.1,0.,.15)],ray_origin_container=[.8,0.,.3],
        initial_clock_ns=clock.now,acquisition_stamps_ns=[clock.now+i+1 for i in range(3)]),indent=2))
    failure=None
    try:
        for index in range(3):
            clock.now+=1;observe(f,'initial-%d'%index)
        f.boundary=Boundary(f,directory)
        # The O factory also installs its passive receipt subscription. These
        # factory controls do not feed receipts; the real ROS wire gate does.
        f.boundary.create_subscription=lambda *args,**kwargs:SimpleNamespace(arguments=args)
        f.port=operation_map_port(f.boundary,backend='grid_g',scene_config=f.scene,
            param=lambda name,default:f.parameters.get(name,default),call=f.boundary.call,recorder=None)
        f.root=SimpleNamespace(map_port=f.port,revision='scene')
        f.request=SimpleNamespace(request_id='prepare-map',expected_map_epoch=f.store.identity.epoch,
            expected_map_revision=f.store.identity.revision)
        yield f
    except BaseException as error:
        import traceback
        failure=dict(type=type(error).__name__,message=str(error),traceback=traceback.format_exc())
        raise
    finally:
        if f.port:f.port._await_releases(time.monotonic()+2.)
        (directory/'owner_states.bin').write_bytes(bytes(mapper._grid))
        (directory/'owner_active.bin').write_bytes(bytes(mapper._active))
        (directory/'manifest.json').write_text(json.dumps(dict(capture_complete=True,
            replay_possible=True,scope='analytical map interface only',failure=failure,
            resources=dict(f.store._query_registry.resource_summary()),
            requests=[name for name,_ in f.boundary.requests] if f.boundary else []),indent=2))


def capture(f,**kwargs):
    return JointOperationPrepareNode._capture_map(f.root,f.request,time.monotonic()+3.,**kwargs)


def test_g_capture_binds_full_native_evidence_and_uuid(g_case):
    f=g_case;surface,volume,source=capture(f)
    assert source.producer=='grid_g' and source.epoch==f.request.expected_map_epoch
    assert source.map_revision==f.request.expected_map_revision
    assert source.last_integrated_stamp_ns==f.clock.now
    assert volume.source==source and volume.resolution_m==.05
    assert volume.states==bytes(f.store.mapper._grid)
    assert volume.active==tuple(map(bool,f.store.mapper._active))
    assert 0 in volume.states
    from luggage_planning.placement_prior.volume import blocked_volume_runs
    assert blocked_volume_runs(volume,surface)
    from luggage_planning.placement_prior.requests import _placement_surface
    _,descriptor=_placement_surface(surface)
    assert descriptor['geometry_hash']==source.geometry_hash
    assert surface.record()['origin_xy_container']==list(volume.origin_container[:2])
    assert f.port.max_age_ms==1000
    assert_released(f,f.boundary)


@pytest.mark.parametrize('latest',[False,True])
def test_expected_revision_is_only_unpinned_for_latest_capture(g_case,latest):
    f=g_case;f.request.expected_map_revision-=1
    if latest:
        _,_,source=capture(f,latest=True)
        assert source.map_revision==f.store.identity.revision
        assert source.epoch==f.request.expected_map_epoch
    else:
        with pytest.raises(ValueError,match='EXPECTED_VERSION_MISMATCH'):capture(f)
    assert_released(f,f.boundary)


@pytest.mark.parametrize('damage',['epoch','geometry','resolution','age'])
def test_capture_rejects_wrong_source_configuration_or_age(g_case,damage):
    f=g_case
    if damage=='epoch':f.request.expected_map_epoch='00000000000000000000000000000073'
    elif damage=='geometry':
        # Construct a valid different scene descriptor, rather than editing its hash.
        from luggage_description.container_geometry import cuboid_from_inner_size
        f.port.config=type(f.port.config).from_descriptor(cuboid_from_inner_size((.5,.4,.4),floor_z=0.).descriptor(),.05)
    elif damage=='resolution':f.port.config=replace(f.port.config,resolution_m=.025)
    else:f.clock.now+=1_000_000_001
    with pytest.raises(ValueError):capture(f)
    assert_released(f,f.boundary)


@pytest.mark.parametrize('damage',['partial_surface','state','active','inactive_occupied'])
def test_partial_or_corrupt_wire_evidence_never_reaches_prepare(g_case,damage):
    f=g_case
    def mutate(name,request,result):
        if damage=='partial_surface' and name=='get_surface_patch_v2':result.is_full=False
        if name!='query_cells_dense_v2':return
        if damage=='state':result.states=[255]*len(result.states)
        elif damage=='active':result.active=[255]*len(result.active)
        elif damage=='inactive_occupied':result.active=[0]*len(result.active)
    f.boundary.mutate=mutate
    with pytest.raises(ValueError):capture(f)
    assert_released(f,f.boundary)


def test_content_current_keeps_stable_consumer_state_across_fusion_updates(g_case):
    from luggage_mapping.snapshot import MapSnapshot
    f=g_case;before=capture(f)
    checked=MapSnapshot(before[2],before[0],before[1])
    f.clock.now+=1;observe(f,'repeated-observation')
    assert checked.volume.states==bytes(f.store.mapper._grid)
    assert checked.volume.active==tuple(map(bool,f.store.mapper._active))
    assert f.port.planning_current(checked,deadline=time.monotonic()+3.)
    assert_released(f,f.boundary)


def test_reset_cannot_borrow_another_epoch(g_case):
    f=g_case;_,_,original=capture(f)
    result=f.store.apply_update(MapUpdate(operation_id='reset-map',kind=UpdateKind.RESET,
        geometry_hash=f.store.mapper.geometry_hash))
    assert result.accepted
    f.clock.now+=1;observe(f,'new-epoch')
    assert f.store.identity.epoch!=original.epoch
    with pytest.raises(ValueError,match='EXPECTED_VERSION_MISMATCH'):capture(f,latest=True)
    assert_released(f,f.boundary)


def test_owner_call_failure_cannot_fall_back_to_topics(g_case):
    f=g_case;calls=[]
    def fail(client,request,deadline,name,**kwargs):
        calls.append(name);raise TimeoutError('missing query graph')
    f.port.call=fail
    with pytest.raises(TimeoutError,match='missing query graph'):capture(f)
    assert calls==['grid_g_summary']
    assert f.store._query_registry.resource_summary()['sessions']==0


def test_o_factory_keeps_existing_frozen_owner_configuration(g_case,tmp_path):
    f=g_case;config,geometry,settings=configuration(tmp_path)
    values={'observer_geometry_file':str(geometry),'observer_config_file':str(settings)}
    port=operation_map_port(f.boundary,backend='observer',scene_config=f.scene,
        param=lambda name,default:values.get(name,default),call=f.boundary.call,recorder=None)
    assert type(port) is ObserverSnapshotPort and port.config==config and port.max_age_ms==1000
    assert all(client.srv_name.startswith('/uld_occ_observer/') for client in port.clients.values())


@pytest.mark.parametrize('enabled',[False,True])
def test_resolved_geometry_mode_is_not_declared_again(g_case,tmp_path,enabled):
    f=g_case;config,geometry,settings=configuration(tmp_path)
    values={'observer_geometry_file':str(geometry),'observer_config_file':str(settings)}
    declared={'canonical_phase_geometry'}
    def declare_once(name,default):
        if name in declared:raise RuntimeError('parameter already declared: '+name)
        declared.add(name)
        return values.get(name,default)
    port=operation_map_port(f.boundary,backend='observer',scene_config=f.scene,
        param=declare_once,call=f.boundary.call,recorder=None,canonical_geometry=enabled)
    assert port.canonical_geometry is enabled
    assert 'read_cargo_geometry' in port.clients  # Legacy must detect canonical cargo too.


def test_unknown_backend_cannot_select_an_owner(g_case):
    f=g_case
    with pytest.raises(ValueError,match='map_backend'):
        operation_map_port(f.boundary,backend='invalid',scene_config=f.scene,
            param=lambda name,default:default,call=f.boundary.call,recorder=None)
    assert not f.boundary.requests


@pytest.mark.parametrize('damage',['source','query_epoch','query_revision','voxel_digest','query_digest','surface_epoch'])
def test_private_scene_rejects_g_source_binding_corruption(g_case,damage):
    from luggage_mapping.surface import ConfirmedSurface,freeze
    from luggage_planning.placement_prior.volume import blocked_volume_runs
    f=g_case;surface,volume,_=capture(f)
    record=surface.record();confirmation=json.loads(surface.confirmation_json)
    if damage=='source':confirmation['source']['validity_generation']+=1
    elif damage=='query_epoch':confirmation['query_identity']['epoch']='0'*32
    elif damage=='query_revision':confirmation['query_identity']['revision']+=1
    elif damage=='voxel_digest':confirmation['query_identity']['voxel_digest']='b'*64
    elif damage=='query_digest':confirmation['query_identity']['content_digest']='b'*64
    else:record['epoch']='0'*32
    corrupted=ConfirmedSurface(freeze(record),surface.surface_cdr,freeze(confirmation))
    with pytest.raises(ValueError,match='MAP_SURFACE_VOLUME_SOURCE_MISMATCH'):
        blocked_volume_runs(volume,corrupted)
    assert_released(f,f.boundary)


def test_static_g_map_survives_view_departure_without_restamping(g_case):
    f = g_case
    f.port.static_environment = True
    _, original_volume, original_source = capture(f)
    f.clock.now += 60_000_000_000
    _, volume, source = capture(f)
    assert source == original_source
    assert volume.states == original_volume.states
    assert source.last_integrated_stamp_ns < f.clock.now - 1_000_000_000
    assert f.port.current(source, deadline=time.monotonic()+3.)
    assert_released(f, f.boundary)
