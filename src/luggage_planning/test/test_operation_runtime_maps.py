"""Runtime map lifecycle over actual G Store/wire input; no actuator or physics."""
from dataclasses import asdict, replace
import json
from types import SimpleNamespace
import time

import pytest
from moveit_msgs.msg import PlanningScene

from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
from test_cargo_operation_source import observe
from test_preparation_map_inputs import g_case, capture


@pytest.fixture
def runtime_map(g_case):
    f = g_case
    _, _, source = capture(f)
    ports = OperationRuntimePorts.__new__(OperationRuntimePorts)
    from luggage_planning.joint_operation.suffix_prefetch import SuffixPrefetch
    from luggage_planning.joint_operation.pipeline_configuration import PipelineConfiguration
    ports.pipeline = PipelineConfiguration('reference')
    ports.prefetch_job = SuffixPrefetch()
    ports.native = SimpleNamespace(unresolved=lambda:False,next_request=None,witnesses=None)
    ports._reset_goal_state()
    ports.map_backend, ports.map_port = 'grid_g', f.port
    ports.revision, ports.original_source = source.scene_revision, source
    ports.plan = SimpleNamespace(identity=SimpleNamespace(request_id='runtime-map',
        scene_revision=source.scene_revision, geometry_hash=source.geometry_hash,
        map_revision=source.map_revision))
    ports.model = SimpleNamespace(model_sha256='a'*64)
    ports.container = Transform((0., 0., 0.), (0., 0., 0., 1.))
    ports.margin = ports.vertical_margin = 0.
    ports.deadline, ports.cancelled = time.monotonic()+3., lambda: False
    ports.scene = lambda: PlanningScene()
    ports.check_issued = ports.observation_current = lambda *args: True
    ports.records = []
    ports.record = lambda name, raw: ports.records.append((name, json.loads(raw)))
    ports.released = False
    (f.directory/'runtime_input.json').write_text(json.dumps(dict(source=asdict(source),
        scene='empty analytical PlanningScene', margins_m=[0., 0.],
        model_sha256=ports.model.model_sha256, scope='map boundary only'), indent=2))
    try:
        yield f, ports
    finally:
        (f.directory/'runtime_trace.json').write_text(json.dumps(ports.records, indent=2))


def test_runtime_captures_selected_g_source_without_o_reader(runtime_map):
    f, ports = runtime_map
    current = ports.capture()
    assert current.source.producer == 'grid_g'
    assert current.source == ports.original_source
    assert current.volume.states == bytes(f.store.mapper._grid)
    assert ports.refresh.admits(ports.plan.identity, ports.snapshot)
    assert ports.snapshot.map_revision == current.source.map_revision


def test_runtime_unchanged_map_keeps_existing_admission(runtime_map):
    _, ports = runtime_map
    ports.capture()
    assert ports.source_current(ports.snapshot, None)
    assert not ports.retryable_change


def test_repeated_fusion_observation_does_not_discard_original_plan(runtime_map):
    f, ports = runtime_map
    original = ports.original_source
    checked = ports.capture()
    f.clock.now += 1
    observe(f, 'repeat-runtime')
    assert ports.source_current(ports.snapshot, None)
    assert not ports.retryable_change and ports.original_source == original
    assert ports.last_map is checked
    assert ports.records[-1][1]['policy'] == 'lifecycle_and_world'
    assert ports.records[-1][1]['source_admitted'] is True


def test_same_epoch_sensor_update_does_not_revoke_freshly_validated_source(runtime_map):
    f, ports = runtime_map
    checked = ports.capture()
    points = [(.15, .15, .3)]
    (f.directory/'changed_observation.json').write_text(json.dumps(dict(points=points,
        origin=(.8, 0., .3), stamp_ns=f.clock.now+1)))
    f.clock.now += 1
    result = f.store.apply_update(MapUpdate(operation_id='runtime-new-hit', kind=UpdateKind.INTEGRATE_VIEW,
        geometry_hash=f.store.mapper.geometry_hash, settled=True, schema_version=1,
        points=points, origin=(.8, 0., .3), acquisition_stamp_ns=f.clock.now,
        stamp_key=divmod(f.clock.now, 10**9)))
    assert result.accepted
    assert checked.volume.states != bytes(f.store.mapper._grid)
    # 2026-12-11 ruling: no per-voxel SHA equality gate in source_current;
    # same valid epoch passes lifecycle gate while per-leg validate() owns fresh collision checks.
    assert ports.source_current(ports.snapshot, None)
    assert not ports.retryable_change and ports.records[-1][1]['source_admitted'] is True


@pytest.mark.parametrize('field,value', [('config_digest', 'c'*64),
    ('geometry_hash', 'different-hull'), ('validity_generation', None)])
def test_runtime_source_rebinding_cannot_authorize_current_map(runtime_map, field, value):
    _, ports = runtime_map
    if value is None:
        value = getattr(ports.original_source, field)+1
    assert getattr(ports.original_source, field) != value
    ports.original_source = replace(ports.original_source, **{field: value})
    with pytest.raises(ValueError, match='OPERATION_MAP_SOURCE_RESET_OR_REBOUND'):
        ports.capture()


def test_runtime_reset_cannot_read_new_epoch_as_original(runtime_map):
    f, ports = runtime_map
    result = f.store.apply_update(MapUpdate(operation_id='runtime-reset', kind=UpdateKind.RESET,
        geometry_hash=f.store.mapper.geometry_hash))
    assert result.accepted
    f.clock.now += 1
    observe(f, 'after-runtime-reset')
    with pytest.raises(ValueError):
        ports.capture()


def test_runtime_stale_acquisition_is_not_refreshed_by_read(runtime_map):
    f, ports = runtime_map
    f.clock.now += 1_000_000_001
    with pytest.raises(ValueError, match='GRID_G_ACQUISITION_AGE_REFUSED'):
        ports.capture()


def test_runtime_missing_query_service_has_no_o_or_topic_fallback(runtime_map):
    f, ports = runtime_map
    def unavailable(*args, **kwargs):
        raise TimeoutError('declared runtime query unavailable')
    f.port.call = unavailable
    with pytest.raises(TimeoutError, match='query unavailable'):
        ports.capture()


def release_target(ports, *, state='occupied'):
    current = ports.capture()
    surface = current.surface.record()
    cells = [(i, j) for i, row in enumerate(surface['state']) for j, value in enumerate(row) if value == state]
    assert cells, 'fixture must actually contain the requested observed/unknown class'
    i, j = cells[0]
    resolution = surface['resolution_m']
    top = surface['surface_z_container'][i][j] if state == 'occupied' else .2
    target = (surface['origin_xy_container'][0]+(i+.5)*resolution,
              surface['origin_xy_container'][1]+(j+.5)*resolution, top-.025)
    ports.plan.world_from_settled_box = Transform(target, (0., 0., 0., 1.))
    ports.geometry = SimpleNamespace(measured_dimensions_wdh=(resolution*.98, resolution*.98, .05))
    ports.released = True
    ports.release_stamp_ns = current.source.last_integrated_stamp_ns-1
    return current


def test_release_adoption_requires_actual_fresh_observed_top(runtime_map):
    _, ports = runtime_map
    current = release_target(ports)
    adopted = ports.adopt_observed_release(current.source.last_integrated_stamp_ns)
    assert adopted.source == current.source
    assert ports.last_release_coverage['accepted']
    release = next(value for name, value in ports.records if name == 'observed_release.json')
    assert release['actual_acquisition_stamp_ns'] == current.source.last_integrated_stamp_ns
    evidence = ports.records[-1][1]
    assert evidence['temporal_evidence']['reason'] == 'BACKEND_HAS_NO_RECEIPT_WINDOW'
    assert not evidence['static_geometry_qualified']


@pytest.mark.parametrize('temporal_qualified', [False, True])
def test_temporal_release_evidence_cannot_shrink_owned_static_world(runtime_map, temporal_qualified):
    from rclpy.serialization import serialize_message
    from luggage_planning.joint_operation.scenes import _box
    _, ports = runtime_map
    current = release_target(ports)
    world = PlanningScene()
    world.world.collision_objects = [
        _box('joint-operation-placed:this', (.6, .4, .3),
             Transform((0., 0., .7), (0., 0., 0., 1.)), 'world'),
        _box('joint-operation-placed:neighbor', (.4, .5, .3),
             Transform((.7, 0., .7), (0., 0., 0., 1.)), 'world')]
    ports.scene = lambda: world
    original_world = serialize_message(world)
    calls = []
    def qualify(before, after, stamp):
        calls.append((before.source, after.source, stamp))
        return SimpleNamespace(record=lambda: dict(qualified=temporal_qualified,
            cleared_indices=[0] if temporal_qualified else [], reason='controlled_temporal_result'))
    ports.map_port.qualified_free_transitions = qualify
    observed = ports.adopt_observed_release(current.source.last_integrated_stamp_ns)
    assert observed.source == current.source and len(calls) == 1
    assert serialize_message(world) == original_world
    assert current.volume.states == observed.volume.states
    evidence = ports.records[-1][1]
    assert evidence['temporal_evidence']['qualified'] is temporal_qualified
    assert evidence['static_geometry_action'] == 'retain_existing_bound'
    assert evidence['static_geometry_qualified'] is False


def test_top_acceptance_keeps_explorer_receipt_boundary(runtime_map):
    _,ports=runtime_map
    current=release_target(ports)
    calls=[]
    def explore(captured,stamp):
        calls.append((captured,stamp))
        return captured
    result=ports.adopt_observed_release(current.source.last_integrated_stamp_ns,explore=explore)
    assert len(calls)==1 and result is calls[0][0]
    assert ports.last_release_coverage['accepted']


@pytest.fixture
def release_wait_clock(runtime_map, monkeypatch):
    """Expiry follows completed RPC rounds, not host scheduling or CDR I/O."""
    import luggage_mapping.grid_g as grid_g
    import luggage_planning.joint_operation.runtime_ports as runtime_ports
    import test_grid_g_snapshot_port as boundary_fixture
    _, ports = runtime_map
    clock = SimpleNamespace(now=100., waits=[])
    def sleep(seconds):
        clock.waits.append(seconds)
        clock.now += seconds
    controlled = SimpleNamespace(monotonic=lambda: clock.now, sleep=sleep)
    for module in (runtime_ports, grid_g, boundary_fixture):
        monkeypatch.setattr(module, 'time', controlled)
    ports.deadline = clock.now + .025
    return clock


def test_pre_release_observation_cannot_satisfy_post_release_adoption(runtime_map, release_wait_clock):
    _, ports = runtime_map
    current = release_target(ports)
    ports.release_stamp_ns = current.source.last_integrated_stamp_ns
    with pytest.raises(ValueError, match='POST_RELEASE_OBSERVATION_NOT_EVALUATED'):
        ports.adopt_observed_release(current.source.last_integrated_stamp_ns)
    assert release_wait_clock.waits == [.01, .01, .01]


def test_unobserved_release_target_is_not_committed_from_plan(runtime_map, release_wait_clock):
    _, ports = runtime_map
    current = release_target(ports, state='unknown')
    with pytest.raises(ValueError, match='POST_RELEASE_TARGET_NOT_OBSERVED'):
        ports.adopt_observed_release(current.source.last_integrated_stamp_ns)
    assert not ports.last_release_coverage['accepted']
    assert release_wait_clock.waits == [.01, .01, .01]


@pytest.mark.parametrize('fault', ['not_released', 'cancelled'])
def test_release_adoption_respects_phase_and_cancellation(runtime_map, fault):
    _, ports = runtime_map
    if fault == 'not_released':
        reason = 'POST_RELEASE_OBSERVATION_WITHOUT_RELEASE'
    else:
        ports.released = True
        ports.cancelled = lambda: True
        reason = 'POST_RELEASE_OBSERVATION_NOT_EVALUATED'
    with pytest.raises(ValueError, match=reason):
        ports.adopt_observed_release(ports.original_source.last_integrated_stamp_ns)


def test_retired_issuance_never_queries_or_authorizes_dispatch(runtime_map):
    f, ports = runtime_map
    ports.capture()
    count = len(f.boundary.requests)
    ports.check_issued = lambda *args: False
    assert not ports.source_current(ports.snapshot, None)
    assert not ports.retryable_change and len(f.boundary.requests) == count


def test_changed_world_with_stable_map_requires_native_suffix_revalidation(runtime_map):
    _, ports = runtime_map
    ports.capture()
    ports.scene = lambda: PlanningScene(name='changed-world')
    assert not ports.source_current(ports.snapshot, None)
    assert ports.retryable_change and not ports.records[-1][1]['world_equal']
