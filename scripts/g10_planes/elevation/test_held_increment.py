"""S4 controlled recovery at the native camera and map boundaries."""
from dataclasses import replace
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from time import monotonic

import pytest
import yaml

from g10_planes.elevation.held_fixture import build_observer
from g10_planes.elevation.held_increment import start_increment
from g10_planes.elevation.held_views import observe_placed
from g10_planes.integration.support.workload import DIRECTIONS, sizes
from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.placement_prior.contracts import Transform


PADS = (('A', (-.20, -.46, .56, .22), .25975),)
SIZE = sizes()['R08']
GAP = (39, 24)


@pytest.fixture(scope='module')
def setup(tmp_path_factory):
    root = (Path(os.environ['HELD_INCREMENT_OUT']) if 'HELD_INCREMENT_OUT' in os.environ
            else tmp_path_factory.mktemp('increment'))
    root.mkdir(exist_ok=True)
    binary = os.environ.get('HELD_VIEWS_EXECUTABLE') or build_observer(root/'observe_windows')
    return root, binary


def _missing_cells(observation):
    snapshot, evidence, _ = observation
    return {(l.x, l.y) for l in evidence.layers
            if not l.qualified or l.latest_stamp_ns != snapshot.source.last_integrated_stamp_ns}


@pytest.mark.parametrize('mode', ['fresh', 'unrelated'])
def test_one_actual_capture(setup, mode):
    root, binary = setup
    path = root/mode
    first, resume = start_increment(path, binary, pads=PADS)
    initial, evidence, frames = first
    assert len(frames) == initial.source.observed_revision == 3
    assert len(evidence.layers) == 38*34
    assert _missing_cells(first) == {GAP}
    hole, = [l for l in evidence.layers if not l.qualified]
    assert hole.views == 1 and hole.acquisitions == 2
    # Every directed candidate covers the unknown column. Restoring that
    # cell can still meet the area requirement at the same planned height.
    for pose, degrees in DIRECTIONS:
        w, d, _ = PlacementRotation(math.radians(degrees), pose in ('WHD', 'HWD')).extents(SIZE)
        assert w <= .76 and d <= .68
        assert .18 + w/2 > .20 and -.12 + d/2 > -.10
        assert (w*d-.02**2)/(w*d) >= .60

    started = monotonic()
    after = resume(mode)
    assert monotonic()-started <= 20.
    updated, heights, acquired = after
    assert updated.source.observed_revision == 4 and updated.source.map_revision > initial.source.map_revision
    assert updated.source.epoch == initial.source.epoch
    assert updated.source.last_integrated_stamp_ns == 400_000_000
    assert not evidence.current(updated, heights.calibration_digest)
    assert acquired[:3] == frames and len(acquired) == 4
    folder = path/'increment/1'
    receipt, = yaml.safe_load((folder/'observer-reply.yaml').read_bytes())['receipts']
    assert receipt['status'] == 'INTEGRATED' and receipt['hit_keys'] > 0
    assert receipt['frame_sha256'] == sha256((folder/'0.json').read_bytes()).hexdigest()
    assert json.loads((folder/'0.json').read_bytes()) == acquired[-1]
    for filename in ('0.json', '1.json', '2.json', 'states.bin', 'sources.bin', 'columns.csv', 'view.json'):
        assert (path/'initial/0'/filename).read_bytes() == (path/'increment/0'/filename).read_bytes()
    with pytest.raises(ValueError, match='INCREMENT_ALREADY_CONSUMED'):
        resume()
    layer, = [l for l in heights.layers if (l.x, l.y) == GAP]
    if mode == 'unrelated':
        assert GAP in _missing_cells(after)
        assert layer == hole
        assert all(h.point_container[0] > .18+max(SIZE)/2 for l in heights.layers
                   for h in l.hits if h.stamp_ns == updated.source.last_integrated_stamp_ns)
        return
    assert not _missing_cells(after)
    assert layer.views == 2 and layer.acquisitions == 3
    assert {h.frame_stamp_ns for h in layer.hits} == {100_000_000, 300_000_000, 400_000_000}
    z = .26 + SIZE[2]/2
    planned = Transform((.18, -.12, z), PlacementRotation(0., False).quaternion())
    released = replace(planned, translation=(.18, -.12, z+.05))
    post = observe_placed(released, planned, SIZE, initial=updated, frames=acquired, pads=PADS,
                          binary=binary, release_ns=1_000_000_000, settled_ns=2_000_000_000,
                          path=path/'post')
    assert post['accepted'] and post['overlap_rejected']
    assert post['coverage']['matched_columns'] == post['coverage']['expected_columns'] > 0
    assert post['next_query']['reason'] == 'edge_occupied_overlap'
