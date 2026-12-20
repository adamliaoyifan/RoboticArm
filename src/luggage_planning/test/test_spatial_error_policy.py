"""Declared bounds qualify geometry conditionally, never sensor calibration."""
from dataclasses import replace
from itertools import product
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry,PlacedGeometry
from luggage_mapping.source import OperationMapSource
from luggage_mapping.snapshot import MapVolume
from luggage_mapping.receipt_window import FreshFreeTransitions
from luggage_planning.joint_operation.spatial_error_policy import (
    SpatialErrorPolicy,load_spatial_sources,phase_geometry_parameters)
from luggage_planning.joint_operation.settled_geometry import qualify_settled_geometry


def policy():
    return SpatialErrorPolicy(1,'engineering_assumption','container_link',(.01,)*3,('d555',),'explicit test assumption')


def scene(resolution):
    r=resolution
    attachment=freeze_geometry((12*r,)*3,(0.,0.,-6*r),(0.,0.,0.,1.),EnvelopeLimits(0.,(0.,)*3,(0.,)*2,0.))
    geometry=carried_geometry(attachment,object_id='cargo',measurement_id='measured')
    geometry=geometry.retain_after_release('release_pending').retain_after_release('placed_retained')
    old=PlacedGeometry(geometry,'container_link',(10*r,)*3,(0.,0.,0.,1.))
    source=OperationMapSource('scene','hull',1,10,8,1002,'a'*64,'ros',1,'b'*64)
    states=np.ones((20,20,20),dtype=np.uint8);states[8:12,8:12,8:12]=2
    observed=NS(source=source,volume=MapVolume(source,r,(0.,)*3,(20,)*3,states.tobytes(),
        (True,)*8000,bytes([1]*8000),(json.dumps(old.record()),)))
    receipt=NS(sensor_id='d555',input_stamp_ns=1001,observation_id='fresh')
    temporal=FreshFreeTransitions(True,'fixture',tuple(map(int,np.flatnonzero(states.ravel()==1))),
                                  (receipt,),'c'*64)
    return old,observed,temporal


@pytest.mark.parametrize('resolution',[.005,.01,.02])
@pytest.mark.parametrize('offset',list(product((-.01,0.,.01),repeat=3)))
def test_27_error_offsets_remain_enclosed_on_three_grids(resolution,offset):
    old,observed,temporal=scene(resolution)
    result=qualify_settled_geometry(old,observed,temporal,policy().bind(observed.source,temporal),top_accepted=True)
    assert result.qualified,result.reason
    assert result.spatial_basis=='engineering_assumption'
    assert result.proof['sensor_calibration_verified'] is False
    assert result.proof['erosion_cells_xyz']==[int(np.ceil(.01/resolution))]*3
    center=np.array(result.authority.collision_pose[0]);half=np.array(result.authority.geometry.collision_dimensions_wdh)/2
    # Independent reference cube and actual shifted corners; no production SAT helper.
    corners=np.array(list(product((8*resolution,12*resolution),repeat=3)))+offset
    assert np.all(corners>=center-half-1e-9) and np.all(corners<=center+half+1e-9)
    assert result.authority.geometry.collision_dimensions_wdh[0]<old.geometry.collision_dimensions_wdh[0]


@pytest.mark.parametrize('change',[dict(version=True),dict(frame_id='world'),dict(source_type='calibrated'),
    dict(error_bound_xyz_m=(True,.01,.01)),dict(error_bound_xyz_m=(-.01,.01,.01)),
    dict(error_bound_xyz_m=(float('nan'),.01,.01)),dict(error_bound_xyz_m=(float('inf'),)*3),
    dict(sensor_ids=()),dict(sensor_ids=('d555','d555')),dict(declaration='')])
def test_invalid_policy_refused(change):
    with pytest.raises(ValueError):replace(policy(),**change)


@pytest.mark.parametrize('change',[dict(epoch='2'),dict(map_revision=11),dict(config_digest='d'*64),
    dict(scene_revision='other'),dict(geometry_hash='other'),dict(last_integrated_stamp_ns=1003)])
def test_binding_cannot_cross_snapshot_identity(change):
    _,observed,temporal=scene(.02)
    bound=policy().bind(observed.source,temporal)
    assert bound.admits(observed.source,temporal.receipts)
    assert not bound.admits(replace(observed.source,**change),temporal.receipts)


def test_window_and_sensor_mismatch_retain_authority():
    old,observed,temporal=scene(.02);bound=policy().bind(observed.source,temporal)
    different=replace(temporal,window_sha256='d'*64)
    result=qualify_settled_geometry(old,observed,different,bound,top_accepted=True)
    assert result.authority is old and result.reason=='SPATIAL_TEMPORAL_WINDOW_MISMATCH'
    other=replace(temporal,receipts=(NS(sensor_id='other',input_stamp_ns=1001),))
    result=qualify_settled_geometry(old,observed,other,policy().bind(observed.source,other),top_accepted=True)
    assert result.authority is old and not result.qualified
    assert policy().bind(observed.source,replace(temporal,qualified=False)) is None


def test_installed_policy_is_shared_and_conflicting_entrypoints_refuse():
    path=Path(get_package_share_directory('luggage_planning'))/'config/settled_spatial_error_1cm.json'
    model=SpatialErrorPolicy.load(path)
    assert model.error_bound_xyz_m==(.01,)*3 and model.frame_id=='container_link'
    selected=phase_geometry_parameters('canonical','builtin_1cm')
    assert selected['settled_geometry_policy_file']==str(path)
    actual,calibration=load_spatial_sources(policy_file=str(path),calibration_file='',canonical=True)
    assert actual.digest()==model.digest() and calibration is None
    with pytest.raises(ValueError,match='CONFLICTING'):
        load_spatial_sources(policy_file=str(path),calibration_file='anything',canonical=True)
    with pytest.raises(ValueError,match='CANONICAL'):
        phase_geometry_parameters('legacy','builtin_1cm')


def test_assumption_update_receipt_never_claims_calibration():
    from luggage_planning.joint_operation.released_geometry_evidence import record_released_geometry_evidence
    old,observed,temporal=scene(.02)
    result=qualify_settled_geometry(old,observed,temporal,policy().bind(observed.source,temporal),top_accepted=True)
    saved=[]
    evidence=record_released_geometry_evidence(observed,observed,1000,
        qualify_transitions=lambda *a:NS(record=lambda:{'qualified':True}),
        qualify_geometry=lambda *a:result,record=lambda name,data:saved.append(json.loads(data)))
    assert evidence['static_geometry_admitted_under_policy']
    assert not evidence['static_geometry_qualified'] and not evidence['sensor_calibration_verified']
    assert evidence['static_geometry_action']=='publish_assumption_conditioned_settled_bound'
    assert saved==[evidence]


def test_both_launch_compositions_forward_identical_spatial_policy(tmp_path,monkeypatch):
    from luggage_sim_runtime import operation_launch
    from luggage_planning.deploy import hardware_packing_launch
    from luggage_planning.joint_operation import certification
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters,normalize_parameters
    monkeypatch.setattr(operation_launch,'Node',lambda **kwargs:kwargs)
    monkeypatch.setattr(hardware_packing_launch,'Node',lambda **kwargs:kwargs)
    # Wiring control only; existing hardware launch tests exercise the real model.
    monkeypatch.setattr(certification,'EndpointModel',lambda *a,**k:NS(model_sha256='synthetic'))
    scene_file=str(Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml')
    xml,semantic='<robot name="test"><link name="world"/></robot>','<robot name="test"/>'
    settings=dict(operation_run_dir=str(tmp_path/'sim'),scene_tf_config=scene_file,
        cargo_map_resolution_m='',operation_search_mode='canonical',operation_settled_geometry_policy_file='builtin_1cm',
        operation_prepare_budget_s=1200.,operation_atlas_mode='disabled',operation_path_cache_scope='run_local')
    nodes,runtime=operation_launch.operation_composition(settings,xml,semantic)
    hardware=hardware_packing_launch.packing_nodes(scene=scene_file,robot_xml=xml,semantic_xml=semantic,
        kinematics={},run_dir=str(tmp_path/'hardware'),observer_config=str(
            Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'),vacuum_backend='stub',
        collision_margin_m=.05,vertical_collision_margin_m=.05,search_mode='canonical',
        settled_geometry_policy_file='builtin_1cm')
    expected=phase_geometry_parameters('canonical','builtin_1cm')
    all_parameters=[runtime]
    for node in nodes+hardware:
        if node['package']=='luggage_planning':
            all_parameters.append(evaluate_parameters(LaunchContext(),normalize_parameters(node['parameters']))[0])
    for parameters in all_parameters:
        assert {key:parameters[key] for key in expected}==expected


def test_legacy_grid_g_runtime_initializes_without_spatial_authority(monkeypatch):
    import luggage_planning.joint_operation.runtime_ports as runtime
    import luggage_planning.joint_operation.scene_admission as admission
    from luggage_mapping.grid_g import GridGSnapshotPort
    legacy = object.__new__(GridGSnapshotPort)
    legacy.max_age_ms = 1000
    monkeypatch.setattr(runtime, 'EndpointModel', lambda *a, **k: NS())
    monkeypatch.setattr(runtime, 'operation_map_port', lambda *a, **k: legacy)
    monkeypatch.setattr(admission, 'StaticWorldAdmission', lambda *a, **k: NS())
    values = dict(frame_scene_revision='test', container_translation=[0.,0.,0.],
                  container_quaternion_xyzw=[0.,0.,0.,1.], map_backend='grid_g')
    class Initialized(Exception):
        pass
    class Node:
        def has_parameter(self, name): return name in values
        def get_parameter(self, name): return NS(value=values[name])
        def declare_parameter(self, name, default, descriptor=None): return NS(value=default)
        def create_client(self, *args): raise Initialized()
    ports = object.__new__(runtime.OperationRuntimePorts)
    with pytest.raises(Initialized):
        ports.__init__(Node(), record=lambda *a, **k: None)
    assert ports.map_port is legacy
    assert ports.settled_spatial_policy is None and ports.settled_spatial_model is None
