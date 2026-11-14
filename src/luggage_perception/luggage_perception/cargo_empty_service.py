"""Typed explicit-empty boundary; the Store remains the only state writer."""
from luggage_perception.cargo_empty_initialization import EmptyDeclaration
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind, UpdateStatus


class EmptyInitializationService:
    def __init__(self, node, store, *, callback_group, publish_snapshot, authorize=None):
        from luggage_msgs.srv import InitializeCargoEmpty
        self.store, self.publish_snapshot, self.authorize = store, publish_snapshot, authorize
        self.service = node.create_service(InitializeCargoEmpty, '/cargo_map/initialize_empty',
            self.initialize, callback_group=callback_group)

    def initialize(self, request, response):
        if self.authorize:
            try:
                self.authorize()
            except (ValueError, RuntimeError) as error:
                response.reason = str(error)
                return response
        result = self.store.apply_update(MapUpdate(
            operation_id=request.initialization_id, kind=UpdateKind.INITIALIZE_EMPTY,
            geometry_hash=request.geometry_hash,
            initialization=EmptyDeclaration(request.producer, request.expected_epoch,
                request.config_digest, request.declared_by)))
        response.accepted = result.status in (UpdateStatus.ACCEPTED, UpdateStatus.ALREADY_PROCESSED)
        response.replay = result.status is UpdateStatus.ALREADY_PROCESSED
        response.reason = result.reason
        response.epoch, response.map_revision = result.identity.epoch, result.identity.revision
        # Bind the response to the transaction, not a later concurrent status.
        # Refusals carry no accepted validity generation.
        response.validity_generation = result.details.get('validity_generation', 0)
        for name in ('initialization_id', 'declared_by', 'initialization_stamp_ns'):
            setattr(response, name, getattr(result.snapshot, name))
        if result.accepted:
            self.publish_snapshot(result.snapshot)
        return response
