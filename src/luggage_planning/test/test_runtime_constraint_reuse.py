"""Exact constraint relation and real runtime admission; analytical maps only."""
from dataclasses import asdict, replace
import hashlib
import itertools
import json
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene

from luggage_mapping.constraint_reuse import compare_motion_constraints
from luggage_mapping.snapshot import MapSnapshot, MapVolume, same_native_collision_content
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface, freeze
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.volume import blocked_volume_runs


def make_snapshot(states, producer='observer', *, active=None, resolution=.1,
                  origin=(0., 0., 0.), ceiling=None, surface_state='unknown', top=None,
                  revision=1):
    states = bytes(states)
    source = OperationMapSource('scene', 'hull', '1' if producer == 'observer' else 'a'*32,
        revision, revision, revision, 'c'*64, 'ros', 1, hashlib.sha256(states).hexdigest(),
        producer=producer)
    surface = dict(contract_version=2, kind='surface', frame_id='container_link',
        height_datum='container_origin', length_unit='m', stamp_ns=revision,
        time_basis='acquisition', scene_revision='scene', request_id='case',
        map_revision=revision, geometry_hash='hull', epoch=source.epoch,
        floor_z_container=origin[2], ceiling_z_container=ceiling if ceiling is not None else origin[2]+len(states)*resolution,
        resolution_m=resolution, origin_xy_container=list(origin[:2]),
        state=[[surface_state]], surface_z_container=[[top]],
        confidence=[['unknown' if surface_state == 'unknown' else 'sensor']],
        content_digest=source.content_sha256)
    if producer == 'observer':
        confirmation = dict(source='observer', observer_source=asdict(source))
    else:
        confirmation = dict(producer='grid_g', source=asdict(source), query_identity=dict(
            epoch=source.epoch, revision=revision, voxel_digest=source.content_sha256,
            content_digest=source.content_sha256))
    return MapSnapshot(source, ConfirmedSurface(freeze(surface), b'analytical-no-ros-surface', freeze(confirmation)),
        MapVolume(source, resolution, origin, (1, 1, len(states)), states,
                  tuple(active) if active is not None else (True,)*len(states)))


@pytest.fixture
def evidence(tmp_path):
    records = []
    def capture(old, new):
        # Lossless analytical inputs, including provenance, survive failed asserts.
        for name, value in [('checked', old), ('current', new)]:
            record = dict(source=asdict(value.source), surface=value.surface.record(),
                confirmation=json.loads(value.surface.confirmation_json),
                volume={**asdict(value.volume), 'states':list(value.volume.states), 'evidence_sources':list(value.volume.evidence_sources)})
            (tmp_path/(name+'.json')).write_text(json.dumps(record, indent=2))
        result = compare_motion_constraints(old, new)
        records.append(asdict(result))
        return result
    yield capture
    (tmp_path/'verdicts.json').write_text(json.dumps(records, indent=2))


@pytest.mark.parametrize('producer', ['observer', 'grid_g'])
@pytest.mark.parametrize('before,after', list(itertools.product(range(3), repeat=2)))
def test_all_state_transitions_keep_unknown_blocked(producer, before, after, evidence):
    old, new = make_snapshot([before], producer), make_snapshot([after], producer, revision=2)
    result = evidence(old, new)
    assert result.compatible == (before != 1 or after == 1)
    assert result.added_blocked == int(before == 1 and after != 1)
    assert result.removed_blocked == int(before != 1 and after == 1)
    assert same_native_collision_content(old, new) == (before == after)
    if result.compatible:
        for padding_xy, padding_z in itertools.product((0., .02), (0., .01)):
            assert_padded_containment(old, new, padding_xy, padding_z)


def assert_padded_containment(old, new, padding_xy, padding_z):
    def bounds(snapshot):
        pads = (padding_xy, padding_xy, padding_z)
        return [(tuple(c-d/2-p for c,d,p in zip(center,size,pads)),
                 tuple(c+d/2+p for c,d,p in zip(center,size,pads)))
                for center,size in blocked_volume_runs(snapshot.volume, snapshot.surface)]
    for low, high in bounds(new):
        assert any(all(a <= b+1e-12 and c >= d-1e-12 for a,b,c,d in zip(lo,low,hi,high))
                   for lo,hi in bounds(old))


@pytest.mark.parametrize('padding_xy,padding_z', list(itertools.product((0., .02), (0., .01))))
@pytest.mark.parametrize('before,after,active', [
    ([2, 2, 2, 2], [2, 1, 1, 2], [True]*4),
    ([0, 2, 0, 2], [1, 1, 1, 1], [True]*4),
    ([0, 2, 0, 2], [0, 0, 0, 1], [False, True, False, True]),
    ([2, 2, 2, 2], [0, 0, 0, 0], [True]*4),
])
def test_actual_vertical_run_boxes_preserve_padded_containment(
        before, after, active, padding_xy, padding_z, evidence):
    old = make_snapshot(before, active=active, ceiling=.35)
    new = make_snapshot(after, active=active, ceiling=.35, revision=2)
    assert evidence(old, new).compatible
    assert_padded_containment(old, new, padding_xy, padding_z)


@pytest.mark.parametrize('field,value', [
    ('states', b''), ('states', b'\x03'), ('active', ()), ('active', (1,)),
    ('dimensions_xyz', (1,1,2)), ('dimensions_xyz', (1,1,0)),
    ('resolution_m', float('nan')), ('origin_container', (0.,0.)),
])
def test_malformed_volume_cannot_prove_reuse(field, value, evidence):
    old = make_snapshot([0])
    new = replace(old, volume=replace(old.volume, **{field:value}))
    with pytest.raises(ValueError): evidence(old, new)


@pytest.mark.parametrize('kwargs,relation', [
    ({'resolution':.2}, 'grid_changed'), ({'origin':(.1,0.,0.)}, 'grid_changed'),
    ({'states':[0,0]}, 'grid_changed'), ({'active':[False]}, 'active_mask_changed'),
    ({'ceiling':.09}, 'surface_changed'),
    ({'surface_state':'free', 'top':0.}, 'surface_changed'),
])
def test_changed_grid_mask_or_surface_requires_new_proof(kwargs, relation, evidence):
    old = make_snapshot([0])
    new = make_snapshot(**{'states':[0], **kwargs})
    assert evidence(old, new).relation == relation
    assert not evidence(old, new).compatible


@pytest.mark.parametrize('field,value', [
    ('floor_z_container', -.1), ('ceiling_z_container', .09),
    ('resolution_m', .2), ('origin_xy_container', [.1,0.]),
    ('state', [['free']]), ('surface_z_container', [[.01]]),
])
def test_individual_surface_fields_never_silently_reuse(field, value, evidence):
    old = make_snapshot([2], surface_state='occupied', top=.05)
    record = old.surface.record(); record[field] = value
    new = replace(old, surface=replace(old.surface, record_json=freeze(record)))
    try:
        result = evidence(old, new)
    except ValueError:
        return  # Malformed/binding-mismatched surface is also a refusal.
    assert not result.compatible


def runtime(old, new, records):
    ports = OperationRuntimePorts.__new__(OperationRuntimePorts)
    from luggage_planning.joint_operation.pipeline_configuration import PipelineConfiguration
    ports.pipeline = PipelineConfiguration()
    ports.plan = SimpleNamespace(identity=SimpleNamespace(request_id='case', scene_revision='scene',
        geometry_hash='hull', map_revision=old.source.map_revision))
    ports.original_source = old.source
    ports.revision, ports.deadline = 'scene', 100.
    ports.map_port = SimpleNamespace(capture=lambda **kwargs:new)
    ports.last_map = old
    ports._last_scene = PlanningScene()
    ports.scene = lambda: PlanningScene()
    ports.check_issued = ports.observation_current = lambda *args:True
    ports.released = False
    ports.record = lambda name, raw:records.append((name,json.loads(raw)))
    return ports, SimpleNamespace(scene_revision='scene', geometry_hash='hull',
        map_revision=old.source.map_revision, surface_content_hash='')


@pytest.mark.parametrize('producer', ['observer', 'grid_g'])
@pytest.mark.parametrize('after', [0, 1, 2])
def test_real_runtime_keeps_checked_source_plan_and_time(producer, after, evidence, tmp_path):
    old, new = make_snapshot([2], producer), make_snapshot([after], producer, revision=2)
    evidence(old, new)
    records = []
    ports, snapshot = runtime(old, new, records)
    # source_current replaces its private Snapshot record, never caller state.
    from dataclasses import make_dataclass
    snapshot = make_dataclass('Probe', [(k,type(v)) for k,v in vars(snapshot).items()])(**vars(snapshot))
    plan = ports.plan
    assert ports.source_current(snapshot, None)
    assert ports.plan is plan and ports.last_map is old and ports.original_source is old.source
    assert old.source.last_integrated_stamp_ns == 1 and snapshot.map_revision == 1
    assert not ports.retryable_change
    verdict = records[-1][1]
    assert verdict['policy'] == 'lifecycle_and_world'
    assert verdict['source_admitted'] is True
    assert verdict['world_equal'] is True
    assert verdict['checked_revision'] == old.source.map_revision
    assert verdict['current_revision'] == new.source.map_revision
    (tmp_path/'runtime.json').write_text(json.dumps(records, indent=2))


@pytest.mark.parametrize('producer', ['observer', 'grid_g'])
@pytest.mark.parametrize('fault', ['epoch', 'config', 'generation',
    'world', 'observation', 'certificate', 'attachment'])
def test_runtime_lifecycle_and_world_gates_remain_mandatory(producer, fault, evidence, tmp_path):
    old, new = make_snapshot([1], producer), make_snapshot([1], producer, revision=2)
    evidence(old, new)
    records = []
    ports, values = runtime(old, new, records)
    from dataclasses import make_dataclass
    snapshot = make_dataclass('Probe', [(k,type(v)) for k,v in vars(values).items()])(**vars(values))
    if fault in ('epoch', 'config', 'generation'):
        field, value = {'epoch':('epoch', '2' if producer=='observer' else 'b'*32),
            'config':('config_digest','d'*64), 'generation':('validity_generation',2)}[fault]
        ports.original_source = replace(old.source, **{field:value})
    if fault == 'world': ports.scene = lambda: PlanningScene(name='changed')
    if fault == 'observation': ports.observation_current = lambda:False
    if fault == 'certificate': ports.check_issued = lambda *args:False
    geometry = None
    if fault == 'attachment':
        geometry = object()
        ports.node = SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2)))
        ports.provider = SimpleNamespace(expire_stale=lambda *args:None,
            latest_record=lambda *args:SimpleNamespace(evidence_digest='different'))
        ports.actual = SimpleNamespace(evidence=SimpleNamespace(digest=lambda:'original'))
    assert not ports.source_current(snapshot, geometry)
    (tmp_path/'runtime.json').write_text(json.dumps(records, indent=2))


@pytest.mark.parametrize('producer', ['observer', 'grid_g'])
def test_runtime_source_current_allows_minor_voxel_updates_within_same_valid_epoch(producer, evidence):
    old = make_snapshot([1], producer, revision=1)
    new = make_snapshot([2], producer, revision=2, surface_state='occupied', top=0.05)
    evidence(old, new)
    records = []
    ports, values = runtime(old, new, records)
    from dataclasses import make_dataclass
    snapshot = make_dataclass('Probe', [(k,type(v)) for k,v in vars(values).items()])(**vars(values))
    assert ports.source_current(snapshot, None)
    assert not ports.retryable_change
    assert records[-1][1]['policy'] == 'lifecycle_and_world'
    assert records[-1][1]['current_revision'] == 2


def test_runtime_source_current_uses_lightweight_lifecycle_check_without_voxel_capture(evidence):
    old = make_snapshot([1], 'observer', revision=1)
    new = make_snapshot([2], 'observer', revision=2)
    evidence(old, new)
    records = []
    ports, values = runtime(old, new, records)
    called = []
    def fail_capture(**kwargs):
        raise AssertionError('source_current must not download voxel pages when lifecycle check exists')
    def lifecycle_check(*, scene_revision, expected_epoch, deadline):
        called.append((scene_revision, expected_epoch))
        return new.source
    ports.map_port = SimpleNamespace(capture=fail_capture, check_source_lifecycle=lifecycle_check)
    from dataclasses import make_dataclass
    snapshot = make_dataclass('Probe', [(k,type(v)) for k,v in vars(values).items()])(**vars(values))
    assert ports.source_current(snapshot, None)
    assert called == [('scene', old.source.epoch)]
    assert records[-1][1]['current_revision'] == 2


def test_newly_seen_floor_is_weaker_but_changed_support_and_new_obstacles_are_not():
    old=make_snapshot([0,0])
    free=make_snapshot([1,1],surface_state='free',top=0.,revision=2)
    assert not compare_motion_constraints(old,free).compatible
    result=compare_motion_constraints(old,free,allow_free_discovery=True)
    assert result.compatible and result.added_blocked==0 and result.removed_blocked==2
    occupied=make_snapshot([2,1],surface_state='occupied',top=.1,revision=2)
    assert not compare_motion_constraints(old,occupied,allow_free_discovery=True).compatible
    moved_top=make_snapshot([2,1],surface_state='occupied',top=.2,revision=3)
    assert not compare_motion_constraints(occupied,moved_top,allow_free_discovery=True).compatible
