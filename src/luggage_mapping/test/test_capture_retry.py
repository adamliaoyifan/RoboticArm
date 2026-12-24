"""Exercise the complete O reader with generated service responses and a controlled clock."""
from concurrent.futures import Future
from types import SimpleNamespace as NS

import pytest

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping import observer
from luggage_mapping.surface import freeze
from uld_occ_observer.msg import SnapshotIdentity, ValidityStamp
from uld_occ_observer.srv import GetSnapshot, ReadCargoGeometry, ReadCells, ReadSurface, ReleaseSnapshot


@pytest.fixture
def reader(monkeypatch):
    hull = cuboid_from_inner_size((1., 1., 1.), floor_z=.5).descriptor()
    config = observer.ObserverConfiguration(freeze(hull), 1/64, 'a'*64, (64, 64, 64))
    log = NS(now=0., loss_time=0., lost_handles={'1'}, status='OK', release_status='OK',
             events=[], gets=[], cells=[], unknown_handles={'1'})
    monkeypatch.setattr(observer, 'time', NS(monotonic=lambda: log.now))

    def release(request):
        log.events.append(('release', request.handle))
        future = Future()
        future.set_result(ReleaseSnapshot.Response(status=log.release_status))
        return future

    def call(client, request, deadline, stage, **kwargs):
        assert deadline == 1. and log.now < deadline
        if isinstance(request, GetSnapshot.Request):
            assert request.expected_epoch == 1 and not request.allow_stale
            log.gets.append(request)
            handle = str(len(log.gets))
            log.events.append(('get', handle))
            if log.status != 'OK':
                return GetSnapshot.Response(status=log.status)
        else:
            handle = request.handle
        ident = SnapshotIdentity(epoch=1, map_revision=6 + int(handle), observed_revision=8 + int(handle),
            last_integrated_stamp_ns=12_000_000_000, geometry_hash=hull['geometry_hash'],
            config_digest=config.config_digest, clock_domain='ros')
        common = dict(status='OK', identity=ident,
                      validity=ValidityStamp(state='VALID', epoch=1, generation=2))
        if isinstance(request, GetSnapshot.Request):
            return GetSnapshot.Response(handle=handle, **common)
        if isinstance(request, ReadCargoGeometry.Request):
            log.events.append(('cargo', handle))
            return ReadCargoGeometry.Response(**common)
        # First lease is all unknown. The replacement is all sensor-free.
        known = int(handle not in log.unknown_handles)
        if isinstance(request, ReadSurface.Request):
            log.events.append(('surface', handle))
            return ReadSurface.Response(**common, next_cursor=4096, done=True,
                x=[i % 64 for i in range(4096)], y=[i // 64 for i in range(4096)],
                active_count=[64]*4096, known_count=[64*known]*4096,
                has_occupied=[False]*4096, top_z=[0.]*4096)
        assert isinstance(request, ReadCells.Request) and request.limit == 65536
        log.cells.append((handle, request.cursor))
        if request.cursor == 196608 and handle in log.lost_handles:
            log.now = log.loss_time
            return ReadCells.Response(status='INVALID_OR_EXPIRED_HANDLE')
        data = bytes([known])*request.limit
        return ReadCells.Response(**common, states=data, evidence_sources=data,
            next_cursor=request.cursor+request.limit, done=request.cursor == 196608)

    node = NS(create_client=lambda *args: NS(call_async=release), create_subscription=lambda *args: None)
    port = observer.ObserverSnapshotPort(node, configuration=config, call=call, content_reuse=True)
    log.port = port
    log.capture = lambda revision=None, **kw: port.capture(scene_revision='scene', request_id='capture',
        expected_epoch='1', expected_revision=revision, deadline=1., require_latest=False, **kw)
    return log


def test_page_four_loss_restarts_every_layer_on_a_new_lease(reader):
    result = reader.capture()
    assert reader.events == [(event, handle) for handle in ('1', '2')
                             for event in ('get', 'cargo', 'surface', 'release')]
    assert reader.cells == [(handle, cursor) for handle in ('1', '2')
                            for cursor in (0, 65536, 131072, 196608)]
    assert result.source.map_revision == 8 and result.source.observed_revision == 10
    assert result.volume.states == result.volume.evidence_sources == bytes([1])*64**3
    assert result.surface.record()['state'][0][0] == 'free'


def test_replacement_at_equal_revision_reads_fresh_pages_even_with_cached_content(reader):
    reader.lost_handles.clear()
    reader.unknown_handles.clear()
    call = reader.port.call

    def same_revision(client, request, *args, **kwargs):
        response = call(client, request, *args, **kwargs)
        if isinstance(request, ReadCargoGeometry.Request) and request.handle == '2':
            return ReadCargoGeometry.Response(status='INVALID_OR_EXPIRED_HANDLE')
        response.identity.map_revision = 7
        response.identity.observed_revision = 9
        return response

    reader.port.call = same_revision
    # Warm the cache with the same data that the replacement will return.
    reader.capture()
    reader.cells.clear()
    result = reader.capture()
    assert result.lease_attempts == 2 and reader.port.page_cache_hits == 0
    assert reader.cells == [('3', cursor) for cursor in (0, 65536, 131072, 196608)]


@pytest.mark.parametrize('field,value', [
    ('map_revision', 1), ('observed_revision', 8), ('last_integrated_stamp_ns', 11_999_999_999),
    ('epoch', 2), ('geometry_hash', 'b'*64), ('config_digest', 'b'*64),
    ('generation', 3), ('handle', '1'),
])
def test_replacement_keeps_owner_and_cannot_regress_or_reuse_handle(reader, field, value):
    call = reader.port.call

    def changed(client, request, *args, **kwargs):
        response = call(client, request, *args, **kwargs)
        if len(reader.gets) == 2:
            if field == 'handle':
                response.handle = value
            elif field == 'generation':
                response.validity.generation = value
            else:
                setattr(response.identity, field, value)
                if field == 'epoch':
                    response.validity.epoch = value
        return response

    reader.port.call = changed
    with pytest.raises(ValueError, match='^OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH$'):
        reader.capture()
    assert reader.events[-2:] == [('get', '2'), ('release', '1' if field == 'handle' else '2')]
    assert all(handle == '1' for handle, _ in reader.cells)


@pytest.mark.parametrize('failure', ['twice', 'deadline', 'exact'])
def test_page_four_loss_is_bounded_and_releases_every_lease(reader, failure):
    if failure == 'twice':
        reader.lost_handles.add('2')
    if failure == 'deadline':
        reader.loss_time = 1.
    with pytest.raises(observer.ObservationPageHandleLost, match='INVALID_OR_EXPIRED_HANDLE'):
        reader.capture(7 if failure == 'exact' else None)
    assert len(reader.gets) == (2 if failure == 'twice' else 1)
    assert reader.gets[0].exact_revision == (failure == 'exact')
    assert reader.gets[0].expected_revision == (7 if failure == 'exact' else 0)
    assert [h for event, h in reader.events if event == 'release'] == (
        ['1', '2'] if failure == 'twice' else ['1'])


def test_exact_revision_mismatch_releases_without_reading_pages(reader):
    with pytest.raises(ValueError, match='OBSERVER_LEASE_CONFIGURATION_OR_FRESHNESS_MISMATCH'):
        reader.capture(0)
    assert reader.events == [('get', '1'), ('release', '1')]


def test_strict_survey_can_reserve_the_second_read_for_its_receipt_check(reader):
    with pytest.raises(observer.ObservationPageHandleLost):
        reader.capture(retry_lost_handle=False)
    assert len(reader.gets) == 1 and reader.events[-1] == ('release', '1')


def test_unacknowledged_release_blocks_reacquisition(reader):
    reader.release_status = 'ERROR'
    with pytest.raises(RuntimeError, match='OBSERVER_RELEASE_BACKEND_BUSY'):
        reader.capture()
    assert len(reader.gets) == 1 and reader.events[-1] == ('release', '1')


@pytest.fixture
def single_thread(reader):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    context = rclpy.context.Context()
    rclpy.init(context=context, args=[])
    executor = SingleThreadedExecutor(context=context)
    reader.port._wait_for_release = executor.spin_until_future_complete
    try:
        yield executor
    finally:
        executor.shutdown()
        context.shutdown()


def test_caller_spins_release_and_recording_before_reacquiring(reader, single_thread):
    import rclpy
    node = rclpy.create_node('capture_retry_test', context=single_thread.context)
    single_thread.add_node(node)

    def release(request, response):
        reader.events.append(('release', request.handle))
        response.status = 'OK'
        return response

    try:
        node.create_service(ReleaseSnapshot, '~/release', release)
        client = node.create_client(ReleaseSnapshot, '~/release')
        assert client.wait_for_service(timeout_sec=3.)
        reader.port.clients['release_snapshot'] = client
        reader.port.recorder = lambda name, value: reader.events.append((name, value))
        reader.capture()
        reader.port._await_releases(1.)
    finally:
        node.destroy_node()
    names = [name for name, _ in reader.events]
    assert names == ['get', 'cargo', 'surface', 'observer_release_request',
                     'release', 'observer_release_response'] * 2


def test_done_wire_future_cannot_hide_queued_recording_fault(reader, single_thread):
    from rclpy.task import Future as RosFuture
    wire = RosFuture(executor=single_thread)
    wire.set_result(ReleaseSnapshot.Response(status='OK'))
    reader.port.clients['release_snapshot'].call_async = lambda request: wire

    def record(name, value):
        if name == 'observer_release_response':
            assert wire.done()
            raise OSError('delayed recording failed')

    reader.port.recorder = record
    with pytest.raises(RuntimeError, match='OBSERVER_RELEASE_CAPTURE_FAILED') as raised:
        reader.capture()
    assert isinstance(raised.value.__cause__, OSError)
    assert len(reader.gets) == 1


def test_release_wait_uses_remaining_deadline(reader):
    reader.loss_time = .75
    reader.port.clients['release_snapshot'].call_async = lambda request: Future()
    waits = []
    reader.port._wait_for_release = lambda future, timeout_sec: waits.append(timeout_sec)
    with pytest.raises(RuntimeError, match='OBSERVER_RELEASE_BACKEND_BUSY'):
        reader.capture()
    assert waits == [.25] and len(reader.gets) == 1


@pytest.mark.parametrize('status, error', [
    ('STALE', observer.ObservationSnapshotStale),
    ('SNAPSHOT_PRESSURE', observer.ObservationSnapshotPressure),
    ('INVALIDATED', ValueError),
    ('REVISION_UNAVAILABLE', ValueError),
])
def test_only_transient_acquire_refusals_are_typed(reader, status, error):
    reader.status = status
    with pytest.raises(ValueError, match='^OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH$') as raised:
        reader.capture()
    assert type(raised.value) is error
    assert reader.events == [('get', '1')]
