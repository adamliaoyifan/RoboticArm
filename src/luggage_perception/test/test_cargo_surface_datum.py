"""Surface and native volume must export the same authoritative hull datums."""
from types import SimpleNamespace
import pytest
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.occupancy_map_store import OccupancyMapStore
from luggage_perception.cargo_map_query_service import MapQueryService
from test_cargo_map_query_service import Node,invoke,request,srv


@pytest.mark.parametrize('floor,height',[(.53,1.48),(.53,.37),(.13,.37),(0.,.4)])
def test_native_surface_wire_uses_hull_datums_exactly(floor,height):
    hull=cuboid_from_inner_size((.31,.31,height),floor_z=floor)
    mapper=CargoVolumeMapper((.31,.31,height),(0.,0.,floor+height/2),0.,.05,geometry_descriptor=hull.descriptor())
    store=OccupancyMapStore(mapper)
    service=MapQueryService(Node(),store,object())
    response=invoke(service.surface,srv.GetCargoSurfacePatchV2,request(srv.GetCargoSurfacePatchV2))
    assert response.meta.status=='OK'
    assert response.floor_z_container==response.meta.grid.origin.z==hull.floor_z
    assert response.ceiling_z_container==hull.ceiling_z
    record=mapper.surface_contract_v2('scene','datum')
    assert record['floor_z_container']==hull.floor_z
    assert record['ceiling_z_container']==hull.ceiling_z
