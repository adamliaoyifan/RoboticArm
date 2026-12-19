"""Exercise the real observer assembly boundary, including x-major surface records."""
from dataclasses import replace
import json

import numpy as np
import pytest

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.placement_surface import derive_placement_surface
from luggage_mapping.surface import freeze


def scene(floor=.53, *, slope=False, ripple=False):
    nx, ny, nz = 40, 28, 80
    cell = .01
    hull = cuboid_from_inner_size((nx*cell, ny*cell, nz*cell), floor_z=floor).descriptor()
    config = ObserverConfiguration(json.dumps(hull).encode(), cell, 'a'*64, (nx,ny,nz))
    identity = dict(epoch=2, map_revision=7, observed_revision=15, last_integrated_stamp_ns=123,
                    geometry_hash=hull['geometry_hash'], config_digest='a'*64, clock_domain='ros')
    states = np.ones((nz,ny,nx), np.uint8)
    evidence = np.ones_like(states)
    columns = []
    for x in range(nx):
        for y in range(ny):
            count = nz
            occupied = (x,y) not in {(0,1),(1,2),(2,3)}
            if (x,y) == (0,1):
                states[0,y,x] = evidence[0,y,x] = 0
                count -= 1
            if (x,y) == (2,3):
                evidence[:,y,x] = 2
            layer = 76 + int(slope)*(x//13) + int(ripple)*((x+y)%2)
            if occupied:
                states[layer-1,y,x] = 2
            columns.append(dict(x=x, y=y, active_count=nz, known_count=count,
                                has_occupied=occupied, top_z=floor+layer*cell if occupied else 0.))
    return assemble_snapshot(config, identity, 3, columns, states.tobytes(), scene_revision='g10',
                             request_id='capture', evidence_sources=evidence.tobytes())


@pytest.mark.parametrize('floor', [.53,.60])
def test_datum_and_tri_state(floor):
    snap = scene(floor)
    before = snap.surface.identity
    layer = derive_placement_surface(snap, expected_source=snap.source)
    assert layer.source == snap.source and layer.origin_xy_m == (-.2,-.14)
    assert layer.state.shape == (28,40)
    assert layer.state[1,0] == 'unknown' and np.isnan(layer.surface_z_container[1,0])
    assert layer.state[2,1] == 'free' and layer.surface_z_container[2,1] == floor
    assert layer.confidence[2,1] == 'sensor' and layer.confidence[3,2] == 'verified_geometry'
    assert layer.plane_id[1,0] == layer.plane_id[2,1] == layer.plane_id[3,2] == 0
    assert np.isnan(layer.residual_mm[1,0])
    assert layer.surface_z_container[6,7] == pytest.approx(floor+.76)
    plane, = layer.planes
    assert plane.mean_z_container_m == pytest.approx(floor+.76)
    assert plane.d_m == pytest.approx(-(floor+.76))
    assert plane.mask.sum() == 1117 and plane.area_m2 == pytest.approx(.1117)
    assert plane.contours and layer.source == snap.volume.source
    for field in (layer.state, layer.confidence, layer.plane_id, layer.residual_mm,
                  layer.surface_z_container, plane.mask):
        assert not field.flags.writeable
    assert snap.surface.identity == before


@pytest.mark.parametrize('mode', ['slope','ripple'])
def test_uneven_measured_top_never_becomes_the_fit(mode):
    snap = scene(**{mode:True})
    layer = derive_placement_surface(snap, expected_source=snap.source)
    plane, = layer.planes
    assert plane.peak_to_valley_mm >= 10
    assert plane.rms_mm > 0 and plane.residual_p95_mm > 0
    assert sum(n for _,n in plane.height_counts_m) == plane.cells
    assert len(plane.height_counts_m) >= 2
    np.testing.assert_equal(layer.surface_z_container,
        np.array(snap.surface.record()['surface_z_container'],float).T)
    yy,xx = np.nonzero(plane.mask)
    xy = np.column_stack([xx,yy]) + .5
    xy = xy * layer.resolution_m + layer.origin_xy_m
    normal = np.array(plane.normal)
    fitted = (-plane.d_m - xy@normal[:2])/normal[2]
    assert normal[2] > 0
    np.testing.assert_allclose(fitted, layer.surface_z_container[yy,xx] -
                               layer.residual_mm[yy,xx]/1000, rtol=0., atol=1e-9)


@pytest.fixture(scope='module')
def source_map():
    return scene()


@pytest.mark.parametrize('name,value', [('epoch','3'), ('map_revision',8), ('observed_revision',16),
        ('validity_generation',4), ('scene_revision','other'), ('geometry_hash','other'),
        ('config_digest','f'*64), ('clock_domain','other'), ('content_sha256','b'*64)])
def test_mixed_source_rejected(source_map, name, value):
    with pytest.raises(ValueError):
        wrong = replace(source_map.source, **{name:value})
        derive_placement_surface(source_map, expected_source=wrong)


def test_incomplete_or_inconsistent_evidence(source_map):
    snap = source_map
    for field,value in [('epoch','4'),('validity_generation',5),('frame_id','base'),
                        ('origin_xy_container',[.2,.14]),('surface_z_container',[]),
                        ('confidence',[]), ('floor_z_container',0.), ('stamp_ns',124)]:
        record = snap.surface.record()
        record[field] = value
        with pytest.raises(ValueError):
            derive_placement_surface(replace(snap, surface=replace(snap.surface, record_json=freeze(record))),
                                     expected_source=snap.source)
    with pytest.raises(ValueError):
        derive_placement_surface(replace(snap, volume=replace(snap.volume, states=b'')),
                                 expected_source=snap.source)
    with pytest.raises(ValueError):
        derive_placement_surface(np.zeros((28,40)), expected_source=snap.source)
