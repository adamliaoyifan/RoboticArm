"""Independent installed comparison with the archived S20 bodies and synthetic ties."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from luggage_msgs.srv import ValidateRouteV2
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_decision_tools.pair_replay import ARCHIVE, reference


@pytest.fixture
def fixture(tmp_path):
    source = ARCHIVE/'matrix06'/'inputs03_seed0'/'decision'
    model = json.loads((source/'box01/manifest.json').read_text())['result']['model_resources']
    request = deserialize_message((source/'wire/request.cdr').read_bytes(), ValidateRouteV2.Request)
    binary = Path(get_package_prefix('luggage_decision_core'))/'lib/luggage_decision_core/pair_reference'

    def probe(row, phases, error=None):
        work = tmp_path/row
        work.mkdir()
        poses = work/'poses'
        raw = work/'request.cdr'
        target = work/'trace.jsonl'
        raw.write_bytes(serialize_message(request))
        with poses.open('w') as stream:
            for phase in phases:
                leg = next(item for item in request.legs if item.load_state_index == phase)
                print(phase, *leg.sample_positions_flat[:6], file=stream)
        with (work/'log').open('wb') as log:
            run = subprocess.run([str(binary), model['urdf'], model['srdf'], raw, poses, target],
                                 stdout=log, stderr=subprocess.STDOUT, timeout=20)
        output = (work/'log').read_text()
        if error:
            assert run.returncode != 0 and error in output, output
            return
        assert run.returncode == 0, output
        rows = [json.loads(line) for line in target.read_text().splitlines()]
        assert [r['phase'] for r in rows] == phases
        for r in rows:
            assert reference(r, r['inventory']) >= .002
        return rows
    return request.load_state_scenes[1], probe


def by_shape(row):
    keys = [(p['a'], p['b']) for p in row['inventory'] if p['distance']]
    return dict(zip(keys, row['distances'], strict=True))


def test_loading_and_unloading(fixture):
    _, probe = fixture
    empty, loaded, released = probe('all', [0, 1, 2])
    plain = set(by_shape(empty))
    assert len(plain) == 48
    assert plain == set(by_shape(released)) < set(by_shape(loaded))
    assert all(any(name.startswith('pickup_box#') for name in pair)
               for pair in set(by_shape(loaded)) - plain)
    assert all(p['boolean_self'] and p['distance']
               for p in loaded['inventory'] if p['tool_arm'])


@pytest.mark.parametrize('default', [False, True])
def test_exemptions_refused(fixture, default):
    scene, probe = fixture
    acm = scene.allowed_collision_matrix
    if default:
        acm.default_entry_names.append('camera_link')
        acm.default_entry_values.append(True)
    else:
        i, j = [acm.entry_names.index(name) for name in ('camera_link', 'elfin_link2')]
        acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = True
    probe('forbidden', [1], 'TOOL_ARM_ACM_EXEMPTION_FORBIDDEN')


def payload(row, index):
    name = 'pickup_box#' + str(index)
    return {b if name == a else a: d for (a, b), d in by_shape(row).items() if name in (a, b)}


def test_duplicate_then_reorder_payload(fixture):
    scene, probe = fixture
    shape = scene.robot_state.attached_collision_objects[0].object
    shape.primitives.append(deepcopy(shape.primitives[0]))
    shape.primitive_poses.append(deepcopy(shape.primitive_poses[0]))
    duplicate, = probe('duplicate', [1])
    assert payload(duplicate, 0) and payload(duplicate, 0) == payload(duplicate, 1)
    shape.primitives[1].dimensions[0] *= .4
    shape.primitive_poses[1].position.x += .04
    before, = probe('different', [1])
    assert payload(before, 0) != payload(before, 1)
    shape.primitives.reverse()
    shape.primitive_poses.reverse()
    after, = probe('reordered', [1])
    for i in (0, 1):
        assert payload(before, i) == pytest.approx(payload(after, 1-i), abs=1e-9, rel=0.)


def test_closest_pair_switch_and_omission():
    keys = [dict(a='a#0', b='b#0', distance=True), dict(a='a#0', b='c#0', distance=True)]
    for values, ties in (([.01, .02], [0]), ([.01, .01], [0, 1]), ([.02, .01], [1])):
        row = dict(distances=values, native=.01, native_a='a', native_b='bc'[ties[0]], ties=ties)
        assert reference(row, keys) == .01
        with pytest.raises(ValueError, match='PAIR_COVERAGE'):
            reference({**row, 'distances': values[:1]}, keys)
        with pytest.raises(ValueError, match='PAIR_COVERAGE'):
            reference(row, keys[:1])
        with pytest.raises(ValueError, match='MIN_OR_TIE_MISMATCH'):
            reference({**row, 'ties': []}, keys)
