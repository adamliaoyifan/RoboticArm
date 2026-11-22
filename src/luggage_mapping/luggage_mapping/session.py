"""Selected map lifecycle boundary for an explicitly authorized loading session.

Backend choice happens once. Native service types stay here; callers use the
same initialization, validity and pinned-reference methods for O and G.
"""
from contextlib import contextmanager
import time


class OperationMapSession:
    def __init__(self, node, *, backend, snapshot_port, scene_revision, call):
        if backend == 'observer':
            from uld_occ_observer.srv import GetValidity, InitializeEmpty
            prefix = '/uld_occ_observer'
        elif backend == 'grid_g':
            from luggage_msgs.srv import GetCargoValidity as GetValidity
            from luggage_msgs.srv import InitializeCargoEmpty as InitializeEmpty
            prefix = '/cargo_map'
        else:
            raise ValueError('occupancy_backend must be observer or grid_g')
        self.backend, self.port, self.scene_revision, self.call = backend, snapshot_port, scene_revision, call
        self.node = node
        self.prefix = prefix
        self._verification_client = None
        self.validity_type, self.initialize_type = GetValidity, InitializeEmpty
        self.validity_client = node.create_client(GetValidity, prefix+'/get_validity')
        self.initialize_client = node.create_client(InitializeEmpty, prefix+'/initialize_empty')
        self.ready_clients = (self.validity_client, self.initialize_client)

    def validity(self, *, deadline=None, stage='map_validity'):
        limit = time.monotonic()+10. if deadline is None else deadline
        result = self.call(self.validity_client, self.validity_type.Request(), limit, stage)
        if self.backend == 'grid_g' and result.backend != 'grid_g':
            raise ValueError('MAP_SESSION_BACKEND_MISMATCH')
        return result

    def initialize_empty(self, initialization_id, declared_by, *, deadline=None):
        limit = time.monotonic()+10. if deadline is None else deadline
        current = self.validity(deadline=limit, stage='initial_validity')
        geometry = self.port.config.descriptor()['geometry_hash']
        if self.backend == 'observer':
            request = self.initialize_type.Request(expected_epoch=current.epoch,
                geometry_hash=geometry, config_digest=self.port.config.config_digest,
                declaration_id=initialization_id, declared_by=declared_by)
        else:
            request = self.initialize_type.Request(expected_epoch=current.epoch,
                geometry_hash=geometry, config_digest=current.config_digest,
                initialization_id=initialization_id, declared_by=declared_by, producer='grid_g')
        result = self.call(self.initialize_client, request, limit, 'initialize_empty')
        accepted = result.status == 'OK' if self.backend == 'observer' else result.accepted
        if not accepted:
            reason = result.status if self.backend == 'observer' else result.reason
            raise RuntimeError('INITIALIZE_EMPTY:'+reason)
        return result

    @contextmanager
    def pin_identity(self, *, deadline=None):
        # Preparation may retain the token/lease beyond acquisition; it still
        # captures its own complete map. A reference is not an execution permit.
        limit = time.monotonic()+10. if deadline is None else deadline
        current = self.validity(deadline=limit, stage='prepare_validity')
        with self.port.pin_reference(scene_revision=self.scene_revision,
                request_id='prepare-reference', expected_epoch=current.epoch, deadline=limit) as identity:
            yield identity

    def apply_verified_empty(self, record, *, deadline=None):
        from luggage_mapping.verified_empty import VerifiedEmptyRegion
        if self.backend != 'observer' or type(record) is not VerifiedEmptyRegion:
            raise ValueError('TYPED_OBSERVER_VERIFICATION_REQUIRED')
        from uld_occ_observer.srv import ApplyVerifiedEmpty
        limit = time.monotonic()+10. if deadline is None else deadline
        geometry = self.port.config.descriptor()['geometry_hash']
        record.admit_session(scene_revision=self.scene_revision, geometry_hash=geometry,
                             now_ns=self.node.get_clock().now().nanoseconds)
        current = self.validity(deadline=limit, stage='verification_validity')
        if self._verification_client is None:
            self._verification_client = self.node.create_client(ApplyVerifiedEmpty, self.prefix+'/apply_verified_empty')
        request = ApplyVerifiedEmpty.Request(expected_epoch=current.epoch,
            geometry_hash=geometry, config_digest=self.port.config.config_digest, region=record.to_message())
        result = self.call(self._verification_client, request, limit, 'apply_verified_empty')
        if result.status != 'OK':
            raise RuntimeError('APPLY_VERIFIED_EMPTY:'+result.status)
        return result
