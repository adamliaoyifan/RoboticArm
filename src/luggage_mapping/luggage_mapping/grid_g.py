"""G snapshot port: one qualified token, complete native evidence, bounded cleanup.

The owner alone admits lifecycle/confirmation. The reader admits the consumer's
scene, native grid, acquisition age, every page identity and release outcome.
"""
import threading
from contextlib import contextmanager
import time

from luggage_mapping.admission import BACKEND_GRID_G, normalize_epoch
from luggage_mapping.grid_g_snapshot import (
    GridGConfiguration, IDENTITY_FIELDS, assemble_snapshot, native_grid, query_identity,
)
from luggage_mapping.snapshot import same_native_collision_content
from luggage_mapping.source import map_source_from_message
from luggage_mapping.evidence_age import acquisition_age_admitted

DENSE_PAGE_CELLS = 65536
FIXED_SOURCE_FIELDS = ('producer', 'scene_revision', 'geometry_hash', 'epoch',
    'config_digest', 'clock_domain', 'validity_generation',
    'initialization_id', 'declared_by', 'initialization_stamp_ns')
ADVANCING_SOURCE_FIELDS = ('map_revision', 'observed_revision', 'last_integrated_stamp_ns')


def source_progress(original, current):
    return (all(getattr(original, key) == getattr(current, key) for key in FIXED_SOURCE_FIELDS)
        and all(getattr(original, key) <= getattr(current, key) for key in ADVANCING_SOURCE_FIELDS))


class GridGSnapshotPort:
    def __init__(self, node, configuration, call, *, prefix='/cargo_map',
                 max_age_ms, recorder=None, static_environment=False):
        from luggage_msgs.srv import (
            GetCargoMapSummaryV2, GetCargoSurfacePatchV2, QueryCargoCellsDenseV2,
        )
        if (type(configuration) is not GridGConfiguration
                or type(max_age_ms) is not int or max_age_ms <= 0):
            raise ValueError('EXPLICIT_GRID_G_CONFIGURATION_AND_AGE_REQUIRED')
        self.config, self.call, self.max_age_ms = configuration, call, max_age_ms
        if type(static_environment) is not bool:
            raise ValueError('STATIC_ENVIRONMENT_MUST_BE_BOOL')
        self.static_environment = static_environment
        self.node, self.recorder = node, recorder
        self.services = dict(get_summary_v2=GetCargoMapSummaryV2,
            get_surface_patch_v2=GetCargoSurfacePatchV2,
            query_cells_dense_v2=QueryCargoCellsDenseV2)
        self.clients = {name: node.create_client(kind, prefix.rstrip('/')+'/'+name)
                        for name, kind in self.services.items()}
        self._release_lock = threading.Lock()
        self._pending_releases = []
        self._capture_fault = None

    def _request(self, name, request_id, *, acquired=None):
        request = self.services[name].Request()
        q = request.query
        q.request_id, q.frame_id = request_id, 'container_link'
        q.use_current = acquired is None
        if acquired is not None:
            q.snapshot_token = acquired.meta.snapshot_token
            for key in IDENTITY_FIELDS:
                setattr(q.expected_identity, key, getattr(acquired.meta.identity, key))
        return request

    @staticmethod
    def _released(future):
        return (future.done() and future.exception() is None
            and future.result() is not None and future.result().meta.status in ('OK', 'SNAPSHOT_EXPIRED'))

    def _release(self, acquired):
        if not acquired.meta.snapshot_token:
            return
        request = self._request('get_summary_v2', acquired.meta.request_id+'-release', acquired=acquired)
        # An ordinary summary read closes even a retained, no-longer-current
        # token. Requalification here would turn harmless map advance into a leak.
        request.query.release_after_query = True
        with self._release_lock:
            self._pending_releases = [f for f in self._pending_releases if not self._released(f)]
            try:
                if self.recorder:
                    self.recorder('grid_g_release_request', request)
            except Exception as error:
                self._capture_fault = error
            try:
                future = self.clients['get_summary_v2'].call_async(request)
            except Exception as error:
                self._capture_fault = error
                raise
            self._pending_releases.append(future)
        if self.recorder:
            def record_result(completed):
                try:
                    if completed.exception() is None:
                        self.recorder('grid_g_release_response', completed.result())
                except Exception as error:
                    self._capture_fault = error
            future.add_done_callback(record_result)

    def _await_releases(self, deadline):
        with self._release_lock:
            pending = tuple(self._pending_releases)
        for future in pending:
            if not future.done():
                event = threading.Event()
                future.add_done_callback(lambda _future, signal=event: signal.set())
                event.wait(max(0., deadline-time.monotonic()))
            if not self._released(future):
                raise RuntimeError('GRID_G_RELEASE_BACKEND_BUSY')
        if self._capture_fault is not None:
            raise RuntimeError('GRID_G_RELEASE_CAPTURE_FAILED') from self._capture_fault

    def _acquire(self, scene_revision, request_id, deadline):
        self._await_releases(deadline)
        request = self._request('get_summary_v2', request_id)
        request.scene_revision = scene_revision
        return self.call(self.clients['get_summary_v2'], request, deadline,
                         'grid_g_summary', late_response=self._release)

    def _source(self, acquired, scene_revision, request_id):
        meta = acquired.meta
        if (meta.status != 'OK' or not meta.snapshot_token or not meta.complete
                or meta.next_cursor or meta.request_id != request_id):
            raise ValueError('GRID_G_QUALIFIED_SUMMARY_REQUIRED:'+meta.status+':'+meta.reason)
        source = map_source_from_message(acquired.operation_source)
        grid = native_grid(meta.grid)
        declaration_only = source is not None and source.observed_revision == 0
        expected_map_source = 'initial_empty' if declaration_only else 'measured'
        if (source is None or source.producer != 'grid_g'
                or source.scene_revision != scene_revision
                or source.geometry_hash != self.config.descriptor()['geometry_hash']
                or source.epoch != normalize_epoch(meta.identity.epoch, BACKEND_GRID_G)
                or source.map_revision != meta.identity.revision
                or source.content_sha256 != meta.identity.voxel_digest
                or grid != self.config.grid()
                or not acquired.occupancy_confirmed or acquired.map_source != expected_map_source
                or source.last_integrated_stamp_ns != acquired.acquisition_stamp_ns):
            raise ValueError('GRID_G_SOURCE_OR_CONFIGURATION_MISMATCH')
        now_ns = self.node.get_clock().now().nanoseconds
        stamp = source.initialization_stamp_ns if declaration_only else source.last_integrated_stamp_ns
        age_ns = now_ns-stamp
        if not acquisition_age_admitted(age_ns, self.max_age_ms,
                static_environment=self.static_environment, declaration_only=declaration_only):
            raise ValueError('GRID_G_ACQUISITION_AGE_REFUSED')
        return source

    def _admit_page(self, result, acquired, request_id):
        m, a = result.meta, acquired.meta
        if m.status != 'OK':
            raise ValueError('GRID_G_PAGE_REFUSED:'+m.status+':'+m.reason)
        if (m.request_id != request_id
                or m.snapshot_token != a.snapshot_token
                or query_identity(m.identity) != query_identity(a.identity)
                or native_grid(m.grid) != native_grid(a.grid)):
            raise ValueError('GRID_G_PAGE_IDENTITY_OR_GRID_MISMATCH')

    @contextmanager
    def pin_reference(self, *, scene_revision, request_id, expected_epoch, deadline):
        """Qualify a native token without transporting the volume twice."""
        from luggage_mapping.reference import MapReference
        epoch = normalize_epoch(expected_epoch, BACKEND_GRID_G)
        if not epoch:
            raise ValueError('GRID_G_EXPECTED_EPOCH_REQUIRED')
        acquired = self._acquire(scene_revision, request_id, deadline)
        try:
            source = self._source(acquired, scene_revision, request_id)
            if source.epoch != epoch:
                raise ValueError('GRID_G_EXPECTED_VERSION_MISMATCH')
            yield MapReference('grid_g', source.epoch, source.map_revision, source.geometry_hash)
        finally:
            self._release(acquired)

    def capture(self, *, scene_revision, request_id, expected_epoch,
                expected_revision, deadline, require_latest=True):
        epoch = normalize_epoch(expected_epoch, BACKEND_GRID_G)
        if not epoch:
            raise ValueError('GRID_G_EXPECTED_EPOCH_REQUIRED')
        acquired = self._acquire(scene_revision, request_id, deadline)
        try:
            source = self._source(acquired, scene_revision, request_id)
            if (source.epoch != epoch or (expected_revision is not None
                    and source.map_revision != expected_revision)):
                raise ValueError('GRID_G_EXPECTED_VERSION_MISMATCH')
            request = self._request('get_surface_patch_v2', request_id, acquired=acquired)
            patch = self.call(self.clients['get_surface_patch_v2'], request, deadline, 'grid_g_surface')
            self._admit_page(patch, acquired, request_id)
            if not patch.meta.complete or patch.meta.next_cursor:
                raise ValueError('GRID_G_SURFACE_NOT_COMPLETE')
            grid = self.config.grid()
            count = grid.dimensions_xyz[0]*grid.dimensions_xyz[1]*grid.dimensions_xyz[2]
            states, active, cursor, cursors = bytearray(), bytearray(), '', set()
            while len(states) < count:
                request = self._request('query_cells_dense_v2', request_id, acquired=acquired)
                request.query.limit, request.query.cursor = DENSE_PAGE_CELLS, cursor
                page = self.call(self.clients['query_cells_dense_v2'], request, deadline, 'grid_g_dense')
                self._admit_page(page, acquired, request_id)
                n = len(page.states)
                if (not n or n > DENSE_PAGE_CELLS or len(page.active) != n
                        or page.meta.returned_count != n or len(states)+n > count
                        or page.meta.complete != (len(states)+n == count)
                        or (page.meta.complete and page.meta.next_cursor)
                        or (not page.meta.complete and (n != DENSE_PAGE_CELLS
                            or not page.meta.next_cursor or page.meta.next_cursor in cursors))):
                    raise ValueError('GRID_G_DENSE_PAGE_PROGRESS_OR_COMPLETENESS')
                states.extend(page.states); active.extend(page.active)
                cursor = page.meta.next_cursor; cursors.add(cursor)
            inactive = len(active)-sum(active)
            counts = (len(active)-inactive, inactive, states.count(0)-inactive,
                      states.count(1), states.count(2))
            expected_counts = tuple(getattr(acquired, key) for key in (
                'total_voxels', 'inactive_count', 'unknown_count', 'free_count', 'occupied_count'))
            if counts != expected_counts:
                raise ValueError('GRID_G_SUMMARY_VOLUME_DISAGREEMENT')
            snapshot = assemble_snapshot(self.config, source, acquired.meta.identity,
                patch, states, active, request_id=request_id)
            if require_latest and not self.current(source, deadline=deadline):
                raise ValueError('GRID_G_SOURCE_CHANGED_DURING_CAPTURE')
            return snapshot
        finally:
            self._release(acquired)

    def current(self, source, *, deadline):
        if source.producer != 'grid_g':
            return False
        request_id = 'current-'+str(time.monotonic_ns())
        acquired = self._acquire(source.scene_revision, request_id, deadline)
        try:
            current = self._source(acquired, source.scene_revision, request_id)
            return (source_progress(source, current)
                and source.map_revision == current.map_revision
                and source.content_sha256 == current.content_sha256)
        except ValueError:
            return False
        finally:
            self._release(acquired)

    def check_source_lifecycle(self, *, scene_revision, expected_epoch, deadline, require_fresh=False):
        """Acquire/release one qualified summary token; no surface or cell pages."""
        epoch = normalize_epoch(expected_epoch, BACKEND_GRID_G)
        if not epoch:
            raise ValueError('GRID_G_EXPECTED_EPOCH_REQUIRED')
        request_id = 'lifecycle-'+str(time.monotonic_ns())
        acquired = self._acquire(scene_revision, request_id, deadline)
        try:
            current = self._source(acquired, scene_revision, request_id)
            if current.epoch != epoch:
                raise ValueError('GRID_G_EXPECTED_VERSION_MISMATCH')
            stamp = (current.initialization_stamp_ns if current.observed_revision == 0
                     else current.last_integrated_stamp_ns)
            age_ns = self.node.get_clock().now().nanoseconds-stamp
            if require_fresh and not acquisition_age_admitted(age_ns, self.max_age_ms):
                raise ValueError('GRID_G_LIFECYCLE_AGE_REFUSED')
            return current
        finally:
            self._release(acquired)

    def planning_current(self, checked, *, deadline):
        """Lifecycle-only gate; full fresh geometry is certified before motion."""
        from luggage_mapping.source import source_lifecycle_progress
        source = checked.source
        if source.producer != 'grid_g':
            return False
        try:
            current = self.check_source_lifecycle(scene_revision=source.scene_revision,
                expected_epoch=source.epoch, deadline=deadline, require_fresh=True)
        except ValueError:
            return False
        return source_lifecycle_progress(source, current)
