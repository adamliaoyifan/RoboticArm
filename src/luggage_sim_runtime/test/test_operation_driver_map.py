"""The return/observation client consumes the frozen launch map contract."""
from concurrent.futures import Future
import json
import time
from types import SimpleNamespace
import pytest
from luggage_sim_runtime.operation_driver_map import driver_map_parameters
from luggage_planning.joint_operation.map_inputs import operation_map_port
from test_joint_operation_observer import configuration, identity, columns_for
from test_canonical_cargo_geometry import authority
from uld_occ_observer.msg import SnapshotIdentity, ValidityStamp
from uld_occ_observer.srv import GetSnapshot, ReadCargoGeometry, ReleaseSnapshot


@pytest.mark.parametrize('mode', ['canonical','legacy','shared','joint','batched'])
def test_driver_actual_port_captures_registered_cargo_only_in_canonical_mode(tmp_path, mode):
    config,geometry,path=configuration(tmp_path)
    launch=dict(map_owner=dict(backend='observer',geometry_file=str(geometry),
        config_file=str(path),resolution_m=.1),resolved=dict(operation_search_mode=mode))
    parameters=driver_map_parameters(launch)
    released=[]
    def release(request):
        released.append(request.handle)
        future=Future();future.set_result(ReleaseSnapshot.Response(status='OK'));return future
    node=SimpleNamespace(create_client=lambda kind,name:SimpleNamespace(call_async=release),
                         create_subscription=lambda *args,**kwargs:object())
    ident=identity(config);validity=ValidityStamp(state='VALID',epoch=1,generation=2)
    record=json.dumps(authority().record())
    def call(client,request,deadline,stage):
        assert stage=='read_cargo_geometry'
        return ReadCargoGeometry.Response(status='OK',identity=SnapshotIdentity(**ident),
            validity=validity,geometry_json=[record])
    port=operation_map_port(node,backend='observer',scene_config=None,
        param=lambda name,default:parameters.get(name,default),call=call,recorder=None)
    port._get=lambda request,deadline:GetSnapshot.Response(status='OK',handle='lease',
        identity=SnapshotIdentity(**ident),validity=validity,stale=False,age_ns=0)
    states=[1]*64
    def pages(name,*args,**kwargs):
        if name=='read_surface':return columns_for(config,states)
        kwargs['evidence'].extend([1]*len(states))
        return states
    port._pages=pages
    def capture():
        return port.capture(scene_revision='scene',request_id='return-pick-view',
            expected_epoch=1,expected_revision=None,deadline=time.monotonic()+1.,require_latest=False)
    if mode=='canonical':
        captured=capture();assert captured.volume.cargo_geometry_json==(record,)
    else:
        with pytest.raises(ValueError,match='CANONICAL_CARGO_REQUIRES_CANONICAL_CONSUMER'):capture()
    assert released==['lease']


def test_grid_owner_cannot_accept_canonical_contract(tmp_path):
    _,geometry,path=configuration(tmp_path)
    parameters=driver_map_parameters(dict(map_owner=dict(geometry_file=str(geometry),
        config_file=str(path),resolution_m=.1),resolved=dict(operation_search_mode='canonical')))
    with pytest.raises(ValueError,match='CANONICAL_GEOMETRY_REQUIRES_OBSERVER_OWNER'):
        operation_map_port(None,backend='grid_g',scene_config=None,
            param=lambda name,default:parameters.get(name,default),call=None,recorder=None)


def test_unknown_mode_refuses_before_map_creation():
    with pytest.raises(ValueError,match='UNKNOWN_OPERATION_SEARCH_MODE'):
        driver_map_parameters(dict(map_owner={},resolved=dict(operation_search_mode='typo')))
