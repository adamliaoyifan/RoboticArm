"""Analytical empty-view rays through the actual G owner and query services.

No geometry priors, direct voxel writes or fabricated confirmation. This fixture
qualifies native preparation wiring; it is not a deployment sensing model.
"""
from pathlib import Path
import json

import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.serialization import serialize_message

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.occupancy_map_store import OccupancyMapStore,MapUpdate,UpdateKind


class NativeGridGMapFixture:
    def __init__(self,directory,*,node=None,record=None,pitch=.04):
        self.directory=Path(directory);self.directory.mkdir()
        self.clock_ns=12_000_000_000-3;self.sequence=0;self.clock_listeners=[]
        self.descriptor=cuboid_from_inner_size((1.6,1.6,1.),floor_z=.6).descriptor()
        mapper=CargoVolumeMapper((1.6,1.6,1.),(0.,0.,1.1),0.,.05,
            geometry_descriptor=self.descriptor)
        self.store=OccupancyMapStore(mapper,clock_ns=lambda:self.clock_ns,
            epoch='00000000000000000000000000000074')
        # Same empty-view geometry as the O native fixture: every return is
        # below/outside the hull, while the measured ray crosses the volume.
        xy=np.arange(-4.,4.001,pitch,dtype=np.float32)
        self.points=np.array([(x,y,.2) for x in xy for y in xy],dtype=np.float64)
        self.origin=(0.,0.,2.)
        np.savez_compressed(self.directory/'rays.npz',points=self.points,origin=self.origin)
        (self.directory/'input.json').write_text(json.dumps(dict(
            descriptor=self.descriptor,resolution_m=.05,origin_container=self.origin,
            scope='analytical empty-view measured rays, actual owner; no robot motion'),indent=2))
        self.services=None;self.record=record
        for _ in range(3):self.observe()
        if node is not None:
            archive=record
            class RecordedQueryService(MapQueryService):
                def _execute(self,request,response,operation,**kwargs):
                    if archive:archive('grid_g',type(request).__name__+'_request',serialize_message(request))
                    result=super()._execute(request,response,operation,**kwargs)
                    if archive:archive('grid_g',type(result).__name__+'_response',serialize_message(result))
                    return result
            self.services=RecordedQueryService(node,self.store,ReentrantCallbackGroup())

    def observe(self):
        self.clock_ns+=1;self.sequence+=1
        for callback in self.clock_listeners:callback(self.clock_ns)
        result=self.store.apply_update(MapUpdate(operation_id='empty-view-%d'%self.sequence,
            kind=UpdateKind.INTEGRATE_VIEW,geometry_hash=self.store.mapper.geometry_hash,
            settled=True,schema_version=1,points=self.points,origin=self.origin,
            stamp_key=(self.clock_ns//10**9,self.clock_ns%10**9),acquisition_stamp_ns=self.clock_ns))
        self.save('update_%03d'%self.sequence,dict(status=result.status.value,reason=result.reason,
            accepted=result.accepted,stamp_ns=self.clock_ns))
        assert result.accepted,result
        return result

    def reset_empty(self):
        result=self.store.apply_update(MapUpdate(operation_id='reset-%d'%self.sequence,
            kind=UpdateKind.RESET,geometry_hash=self.store.mapper.geometry_hash))
        assert result.accepted,result
        for _ in range(3):self.observe()

    def save(self,name,value):
        (self.directory/(name+'.json')).write_text(json.dumps(value,indent=2))

    def snapshot_receipt(self):
        states=bytes(self.store.mapper._grid);active=bytes(self.store.mapper._active)
        (self.directory/'states.bin').write_bytes(states)
        (self.directory/'active.bin').write_bytes(active)
        value=dict(cells=len(states),active=sum(active),unknown=states.count(0),
            free=states.count(1),occupied=states.count(2),epoch=self.store.identity.epoch,
            revision=self.store.identity.revision,stamp_ns=self.clock_ns,
            resources=dict(self.store._query_registry.resource_summary()))
        self.save('map_receipt',value);return value
