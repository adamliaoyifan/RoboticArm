"""Resolved selected composition and actual O/G native reference adapters."""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import json
import time

import pytest
from rclpy.serialization import serialize_message, deserialize_message
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from luggage_sim_runtime import operation_launch
from luggage_mapping.session import OperationMapSession
from luggage_mapping.observer import ObserverSnapshotPort
from luggage_mapping.grid_g import GridGSnapshotPort
from luggage_mapping.grid_g_snapshot import GridGConfiguration
from luggage_perception.cargo_empty_service import EmptyInitializationService
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.occupancy_map_store import OccupancyMapStore
from test_grid_depth_transaction import mapper
from test_joint_operation_observer import configuration
from test_operation_launch import config


@pytest.mark.parametrize('backend',['observer','grid_g'])
@pytest.mark.parametrize('sources',['rgbd','lidar','rgbd_lidar'])
@pytest.mark.parametrize('resolution',[.01,.02])
def test_one_selected_owner_and_consumer_resolution(tmp_path,monkeypatch,backend,sources,resolution):
    monkeypatch.setattr(operation_launch,'Node',lambda **kwargs:kwargs)
    settings=config(tmp_path)
    settings.update(occupancy_backend=backend, operation_o_sources=sources,
        cargo_map_resolution_m=str(resolution), scene_tf_config=str(
            Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'))
    robot='<robot name="test"><link name="world"/></robot>';semantic='<robot name="test"/>'
    nodes,runtime=operation_launch.operation_composition(settings,robot,semantic)
    params=lambda node:{k:v for d in evaluate_parameters(LaunchContext(),normalize_parameters(node['parameters'])) for k,v in d.items()}
    owners=[n for n in nodes if n['executable'] in ('observer_node','cargo_volume_mapper_node.py')]
    assert len(owners)==1
    frontend=params(next(n for n in nodes if n['executable']=='observer_self_mask_node'))
    assert frontend['direct_lidar_admission'] is True
    assert frontend['deskew_enabled'] is False
    assert frontend['lidar_input_topic']=='/livox/lidar'
    assert not any(n['executable']=='observer_lidar_node.py' for n in nodes)
    owner=owners[0];p=params(owner)
    if backend=='observer':
        assert owner['executable']=='observer_node'
        assert p['ingress_queue_capacity']==p['worker_queue_capacity']==8
        import yaml
        assert yaml.safe_load(Path(p['config_file']).read_text())['resolution_m']==resolution
        assert bool(p['cloud_topic']) == (sources != 'lidar')
        assert bool(p['optical_frame']) == (sources != 'lidar')
        assert bool(p['lidar_cloud_topic'])==(sources in ('lidar','rgbd_lidar'))
    else:
        assert owner['executable']=='cargo_volume_mapper_node.py'
        assert p['resolution']==resolution and p['require_initial_declaration']
        assert p['require_confirmed_map']
        assert bool(p['physical_optical_topic']) == (sources != 'lidar')
        assert bool(p['physical_lidar_topic'])==(sources in ('lidar','rgbd_lidar'))
    placement=params(next(n for n in nodes if n['executable']=='placement_planner_node.py'))
    assert placement['volume_evidence_source']==backend
    assert placement['floor_prior_resolution']==resolution
    if backend=='grid_g': assert placement['volume_grid_g_cells']
    prepared=params(next(n for n in nodes if n['executable']=='joint_operation_prepare_node.py'))
    for values in (runtime,prepared):
        assert values['map_backend']==backend and float(values['cargo_map_resolution_m'])==resolution
    for node in nodes:
        if node['package']=='luggage_planning':
            assert params(node)['robot_description']==robot
            assert params(node)['robot_description_semantic']==semantic
    manifest=json.loads(Path(settings['operation_run_dir'],'launch.json').read_text())
    assert manifest['map_owner']['backend']==backend and not manifest['startup_authorizes_motion']


def test_invalid_backend_has_no_artifact_effect(tmp_path):
    settings=config(tmp_path);settings['occupancy_backend']='other'
    with pytest.raises(ValueError,match='occupancy_backend'):
        operation_launch.operation_composition(settings,'<robot/>','<robot/>')
    assert not Path(settings['operation_run_dir']).exists()


@pytest.mark.parametrize('backend',['observer','grid_g'])
def test_owned_runner_forwards_explicit_backend(backend):
    import importlib.util
    path=Path(__file__).resolve().parents[3]/'scripts/production/simulation.py'
    spec=importlib.util.spec_from_file_location('selected_map_runner',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    command=module.simulation_launch_command('/profile','/run','/deps',backend)
    assert command==['ros2','launch','luggage_gazebo','sim_world.launch.py',
        'profile_config:=/profile','operation_run_dir:=/run','semantic_pydeps_dir:=/deps',
        'occupancy_backend:='+backend]
    with pytest.raises(ValueError):module.simulation_launch_command('/profile','/run','/deps','other')


class NativeBoundary:
    """G real Store/services; O explicit generated replies for the native lease."""
    def __init__(self,backend,folder):
        self.backend,self.folder,self.requests=backend,folder,[]
        self.handlers={};self.handles=set();self.timeout_next=False
        if backend=='grid_g':
            self.owner=OccupancyMapStore(mapper(),clock_ns=lambda:10**9,require_initial_declaration=True)
            MapQueryService(self,self.owner,object())
            EmptyInitializationService(self,self.owner,callback_group=object(),publish_snapshot=lambda _:None)
            self.configuration=GridGConfiguration.from_descriptor(self.owner.mapper.geometry_descriptor,.02)
            self.port=GridGSnapshotPort(self,self.configuration,self.call,max_age_ms=1000)
        else:
            self.configuration,_,_=configuration(folder)
            self.epoch=1;self.initialized=False
            self.port=ObserverSnapshotPort(self,configuration=self.configuration,call=self.call)
        self.session=OperationMapSession(self,backend=backend,snapshot_port=self.port,scene_revision='scene',call=self.call)

    def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10**9))
    def get_logger(self):return SimpleNamespace(error=lambda value:pytest.fail(value))
    def create_subscription(self,kind,name,callback,qos):
        return SimpleNamespace(kind=kind, name=name, callback=callback, qos=qos)

    def create_service(self,kind,name,callback,**kwargs):self.handlers[name]=callback
    def create_client(self,kind,name):
        client=SimpleNamespace(kind=kind,srv_name=name)
        def async_call(request):
            result=Future();result.set_result(self.respond(client,request));return result
        client.call_async=async_call
        return client

    def fill_o_identity(self,identity):
        identity.epoch=self.epoch;identity.map_revision=1
        identity.geometry_hash=self.configuration.descriptor()['geometry_hash']
        identity.config_digest=self.configuration.config_digest;identity.clock_domain='ros'
        identity.initialization_id='declared';identity.declared_by='operator'
        identity.initialization_stamp_ns=10**9

    def respond(self,client,request):
        self.requests.append(client.srv_name)
        request=deserialize_message(serialize_message(request),client.kind.Request)
        response=client.kind.Response();name=client.srv_name.rsplit('/',1)[-1]
        if self.backend=='grid_g':
            if name=='get_validity':
                record=self.owner.lifecycle.record
                for key,value in record.as_dict().items():setattr(response,key,value)
                response.events_json=self.owner.lifecycle.events_json()
            else:response=self.handlers[client.srv_name](request,response)
        elif name=='get_validity':response.epoch=self.epoch
        elif name=='initialize_empty':
            assert request.expected_epoch==self.epoch
            assert request.geometry_hash==self.configuration.descriptor()['geometry_hash']
            assert request.config_digest==self.configuration.config_digest
            self.epoch+=1;self.initialized=True;response.status='OK'
            self.fill_o_identity(response.identity)
        elif name=='get_snapshot':
            assert self.initialized and request.expected_epoch==self.epoch
            assert not request.exact_revision and not request.allow_stale
            response.status='OK';response.handle='lease';self.handles.add('lease')
            self.fill_o_identity(response.identity)
            response.validity.state='VALID';response.validity.epoch=self.epoch;response.validity.generation=2
        elif name=='release_snapshot':
            self.handles.discard(request.handle);response.status='OK'
        else:raise AssertionError(client.srv_name)
        number=len(self.requests)
        (self.folder/f'{number:03d}_{name}_request.cdr').write_bytes(serialize_message(request))
        (self.folder/f'{number:03d}_{name}_response.cdr').write_bytes(serialize_message(response))
        return deserialize_message(serialize_message(response),client.kind.Response)

    def call(self,client,request,deadline,stage,*,late_response=None):
        assert deadline>time.monotonic()
        response=self.respond(client,request)
        if self.timeout_next and late_response:
            self.timeout_next=False;late_response(response)
            raise TimeoutError('late reference')
        return response

    def assert_released(self):
        if self.backend=='grid_g':assert self.owner._query_registry.resource_summary()['sessions']==0
        else:assert not self.handles


@pytest.mark.parametrize('backend',['observer','grid_g'])
@pytest.mark.parametrize('outcome',['pass','caller_refusal','late_reply'])
def test_selected_session_pins_metadata_and_releases_without_volume(tmp_path,backend,outcome):
    boundary=NativeBoundary(backend,tmp_path)
    boundary.session.initialize_empty('declared','operator')
    def pin():
        with boundary.session.pin_identity() as reference:
            assert reference.producer==backend and isinstance(reference.epoch,str)
            assert reference.geometry_hash==boundary.configuration.descriptor()['geometry_hash']
            if backend=='grid_g':assert reference.epoch==boundary.owner.epoch and len(reference.epoch)==32
            if outcome=='caller_refusal':raise ValueError('caller refused')
    if outcome=='late_reply':
        boundary.timeout_next=True
        with pytest.raises(TimeoutError,match='late reference'):pin()
    elif outcome=='caller_refusal':
        with pytest.raises(ValueError,match='caller refused'):pin()
    else:pin()
    boundary.assert_released()
    expected_prefix='/cargo_map/' if backend=='grid_g' else '/uld_occ_observer/'
    assert all(name.startswith(expected_prefix) for name in boundary.requests)
    assert not any('dense' in name or 'surface' in name or 'read_cells' in name for name in boundary.requests)


def test_g_session_rejects_wrong_backend_validity_without_initialization(tmp_path):
    boundary=NativeBoundary('grid_g',tmp_path)
    original=boundary.session.call
    def wrong(*args,**kwargs):
        result=original(*args,**kwargs);result.backend='observer';return result
    boundary.session.call=wrong
    with pytest.raises(ValueError,match='BACKEND_MISMATCH'):
        boundary.session.initialize_empty('declared','operator')
    assert boundary.owner.snapshot().initialization_id==''
