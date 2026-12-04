"""Explicit request lifetime for read-only native V3 connection experience.

Every real RPC retains its V3 envelope and original query identity. Cleanup is
terminal and asynchronous; an unacknowledged cleanup blocks the next owner.
Late replies are recorded by the base port but never adopted after its deadline.
"""
import time

from luggage_description.frame_contracts import vector
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort


class NoConnectionSession:
    def begin(self, request_id, deadline):
        pass

    def finish(self):
        pass


class NativeSessionConnectionPort(NativeSnapshotConnectionPort):
    def __init__(self, node, *, backend, random_seed, direct_check, reuse_graph,
                 max_session_bytes, recorder=None, max_edge_s=2.):
        from luggage_msgs.srv import PlanSnapshotJointPathV3
        super().__init__(node, recorder=recorder, max_edge_s=max_edge_s,
            transport_service=PlanSnapshotJointPathV3,
            service_name='/joint_operation/plan_connection_v3')
        self.transport_service = PlanSnapshotJointPathV3
        self.backend, self.random_seed, self.direct_check = backend, random_seed, direct_check
        self.reuse_graph, self.max_session_bytes = reuse_graph, max_session_bytes
        self.owner = None
        self.cleanup = None
        self.cleanup_identity = None
        self.control_calls = 0

    def begin(self, request_id, deadline):
        if self.owner is not None:
            raise ValueError('CONNECTION_SESSION_ALREADY_ACTIVE')
        if self.cleanup is not None:
            if not self.cleanup.done():
                raise ValueError('CONNECTION_SESSION_CLEANUP_PENDING')
            response = self.cleanup.result()
            if ((response.session_id,response.generation) != self.cleanup_identity
                    or not response.control_success or response.session_reason != 'SESSION_CLOSED'):
                raise ValueError('CONNECTION_SESSION_CLEANUP_UNCONFIRMED')
        self.owner = (request_id, time.monotonic_ns(), int(deadline*1e9))
        self.cleanup = None
        self.cleanup_identity = None

    def transport_request(self, query, *, guide_positions=()):
        if self.owner is None:
            raise ValueError('EXPLICIT_CONNECTION_SESSION_REQUIRED')
        owner, generation, deadline_ns = self.owner
        rows = tuple(vector(row, 6, 'aperture_guide') for row in guide_positions)
        if len(rows) > 64:
            raise ValueError('APERTURE_GUIDE_CAP')
        request = self.transport_service.Request(operation='SOLVE', session_id=owner,
            generation=generation, deadline_monotonic_ns=deadline_ns,
            backend=self.backend, random_seed=self.random_seed, direct_check=self.direct_check,
            reuse_graph=self.reuse_graph, max_session_bytes=self.max_session_bytes,
            sampling_mode='aperture_mixture' if rows else 'global', guide_stddev_rad=.35,
            guide_positions_flat=[value for row in rows for value in row])
        for field in query.get_fields_and_field_types():
            setattr(request, field, getattr(query, field))
        return request

    def control_error(self, response, transport):
        if (response.session_id, response.generation) != (transport.session_id, transport.generation):
            return 'CONNECTION_SESSION_RESPONSE_IDENTITY_MISMATCH'
        if not response.control_success:
            return 'CONNECTION_SESSION_REFUSED:'+response.session_reason
        return ''

    def finish(self):
        if self.owner is None:
            return
        owner, generation, _ = self.owner
        request = self.transport_service.Request(operation='CLOSE', session_id=owner, generation=generation)
        if self.recorder:
            self.recorder('close_request', request)
        self.control_calls += 1
        self.cleanup = self.client.call_async(request)
        self.cleanup_identity = (owner,generation)
        self.owner = None

        def completed(future):
            try:
                response = future.result()
                if self.recorder:
                    self.recorder('close_response', response)
                if ((response.session_id, response.generation) != (owner, generation)
                        or not response.control_success or response.session_reason != 'SESSION_CLOSED'):
                    self.logger.error('CONNECTION_SESSION_CLEANUP_UNCONFIRMED')
            except Exception as error:
                self.logger.error('CONNECTION_SESSION_CLEANUP_FAILED:'+str(error))
        self.cleanup.add_done_callback(completed)
