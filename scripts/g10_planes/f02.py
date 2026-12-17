"""Exercise a real isolated observer, with controlled faults after the first cell page."""
from dataclasses import asdict
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
from f00 import ROOT, locate
from verify import run, verify_files


def compare(out, captured, layer, inputs):
    from luggage_mapping.placement_surface import derive_placement_surface

    oracle = locate(inputs, 'native/source.json').parent
    identity = json.loads((oracle/'source.json').read_bytes())
    assert captured.source.content_sha256 == identity['content_sha256']
    assert layer.source == captured.source
    assert captured.source.observed_revision == identity['observed_revision']+1
    with np.load(oracle/'projection.npz') as reference:
        state = reference['state']
        top = reference['height'] + layer.floor_z_container_m
        top[state == 'free'] = layer.floor_z_container_m
        np.testing.assert_array_equal(state, layer.state)
        np.testing.assert_allclose(top, layer.surface_z_container, rtol=0, atol=1e-9)
    with np.load(locate(inputs, 'final/maps.npz')) as reference:
        np.testing.assert_array_equal(reference['labels'], layer.plane_id)
        np.testing.assert_allclose(reference['residual_mm'], layer.residual_mm, rtol=0, atol=1e-9)
    restored = derive_placement_surface(captured, expected_source=captured.source)
    for name in ('plane_id', 'residual_mm', 'state', 'confidence', 'surface_z_container'):
        np.testing.assert_array_equal(getattr(restored, name), getattr(layer, name))
    np.savez_compressed(out/'layer.npz', state=layer.state.astype(str),
        confidence=layer.confidence.astype(str), absolute_z_m=layer.surface_z_container,
        labels=layer.plane_id, residual_mm=layer.residual_mm)
    patches = [{k:v for k,v in asdict(p).items() if k != 'mask'} for p in layer.planes]
    (out/'planes.json').write_text(json.dumps(dict(source=asdict(layer.source),
        origin_xy_m=layer.origin_xy_m, floor_z_container_m=layer.floor_z_container_m,
        resolution_m=layer.resolution_m, planes=patches), indent=2))
    counts = {s:int(np.count_nonzero(layer.state == s)) for s in ('free','occupied','unknown')}
    assert counts == dict(free=4002,occupied=11309,unknown=14042)
    return counts


def faults(port, node, events, params):
    from fixture_owner import release

    original = port.call
    for fault in ('timeout','identity'):
        def inject(client, req, deadline, stage, **kwargs):
            result = original(client, req, deadline, stage, **kwargs)
            if stage == 'observer_read_cells' and req.cursor:
                events.append(dict(stage='inject', fault=fault, cursor=req.cursor))
                if fault == 'timeout':
                    raise TimeoutError('page timeout')
                result.identity.map_revision += 1
            return result

        port.call = inject
        try:
            port.capture_placement_surface(**params, deadline=time.monotonic()+40)
        except (TimeoutError, ValueError) as exc:
            expected = {'timeout':'page timeout','identity':'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'}
            assert str(exc) == expected[fault], str(exc)
        else:
            raise AssertionError(f'{fault} wrongly admitted')
        finally:
            port.call = original
            release(port, node)


def check(out, args, inputs):
    reference = locate(inputs, 'SHA256SUMS').parent
    verify_files(reference, reference/'SHA256SUMS')
    cli = ROOT/'install/uld_occ_observer/lib/uld_occ_observer/observer_cli'
    env = dict(os.environ, OBSERVER_CORE_CLI=str(cli),
               PYTHONPATH=str(ROOT/'src/luggage_planning/test')+os.pathsep+os.environ['PYTHONPATH'])
    run(out,'tests',[sys.executable,'-m','pytest','-q',ROOT/'src/luggage_mapping/test'],env=env)
    os.environ['ROS_DOMAIN_ID'] = '184'
    from fixture_owner import restored, release
    from luggage_mapping import placement_surface

    assert Path(placement_surface.__file__).resolve().is_relative_to(ROOT/'install')
    with restored(reference,out) as (port,node,events,scene):
        params = dict(scene_revision=scene, request_id='g6', expected_epoch='2',expected_revision=1948)
        faults(port, node, events, params)
        start = len(events)
        snapshot, layer = port.capture_placement_surface(**params,deadline=time.monotonic()+40)
        release(port,node)
        cursors = [e['cursor'] for e in events[start:] if e['stage']=='observer_read_cells']
        assert cursors == list(range(0, len(snapshot.volume.states), 65536))
        handles = [e['handle'] for e in events if e['stage']=='observer_get_snapshot']
        releases = [e['handle'] for e in events if e['stage']=='observer_release_request']
        assert len(handles) == len(set(handles)) == 4 and sorted(handles) == sorted(releases)
        responses = [e['status'] for e in events if e['stage']=='observer_release_response']
        assert responses == ['OK']*len(handles), responses
        counts = compare(out, snapshot, layer, inputs)
        return dict(columns=counts, pages=len(cursors), releases=len(releases),
                    injected=['timeout','identity'], patches=len(layer.planes),
                    module=placement_surface.__file__)
