"""One configuration boundary for experimental native search and routing."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ConnectionConfiguration:
    backend: str = 'legacy'
    interface: str = 'v2'
    random_seed: int = 0  # Zero preserves uncontrolled legacy process RNG.
    direct_check: bool = True
    reuse_graph: bool = False
    routing: str = 'ordered'

    def __post_init__(self):
        if self.backend not in ('legacy', 'rrt_connect', 'lazy_prm', 'eit_star', 'eirm_star'):
            raise ValueError('UNKNOWN_CONNECTION_BACKEND')
        if self.interface not in ('v2', 'v3') or self.routing not in ('ordered', 'aperture_mixture'):
            raise ValueError('UNKNOWN_CONNECTION_INTERFACE_OR_ROUTING')
        if (type(self.random_seed) is not int or not 0 <= self.random_seed <= 2147483647
                or type(self.direct_check) is not bool or type(self.reuse_graph) is not bool):
            raise ValueError('INVALID_CONNECTION_CONFIGURATION')
        if (self.interface == 'v3' or self.backend != 'legacy') and self.random_seed == 0:
            raise ValueError('EXPLICIT_CONNECTION_PROCESS_SEED_REQUIRED')
        if self.reuse_graph and (self.interface != 'v3' or self.backend != 'lazy_prm'):
            raise ValueError('GRAPH_REUSE_REQUIRES_V3_LAZY_PRM')
        if self.routing == 'aperture_mixture' and (self.interface != 'v3' or self.backend == 'legacy'):
            raise ValueError('APERTURE_MIXTURE_REQUIRES_EXPERIMENTAL_V3_BACKEND')

    @property
    def native_parameters(self):
        result = dict(connection_backend=self.backend, connection_direct_check=self.direct_check)
        if self.random_seed:
            result['connection_random_seed'] = self.random_seed
        return result

    @property
    def prepare_parameters(self):
        return dict(connection_backend=self.backend, connection_direct_check=self.direct_check,
            connection_random_seed=self.random_seed, connection_interface=self.interface,
            connection_reuse_graph=self.reuse_graph, connection_routing=self.routing)

    def partition_bytes(self, total_bytes):
        if type(total_bytes) is not int or total_bytes < 1:
            raise ValueError('POSITIVE_SHARED_SEARCH_RESOURCE_LIMIT_REQUIRED')
        if self.interface == 'v2':
            return total_bytes, 0
        native = min(64*1024**2 if self.reuse_graph else 1024**2, total_bytes//4)
        if native < 1024:
            raise ValueError('INSUFFICIENT_CONNECTION_SESSION_RESOURCE_ALLOWANCE')
        return total_bytes-native, native

    def create_port(self, node, *, recorder, max_edge_s, native_bytes):
        from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
        from luggage_planning.joint_operation.connection_session import NativeSessionConnectionPort, NoConnectionSession
        if self.interface == 'v2':
            port = NativeSnapshotConnectionPort(node, recorder=recorder('connection'), max_edge_s=max_edge_s)
            port.attempt_configuration = tuple(self.prepare_parameters.items())
            return port, NoConnectionSession()
        port = NativeSessionConnectionPort(node, backend=self.backend, random_seed=self.random_seed,
            direct_check=self.direct_check, reuse_graph=self.reuse_graph, max_session_bytes=native_bytes,
            recorder=recorder('connection_v3'), max_edge_s=max_edge_s)
        port.attempt_configuration = tuple(self.prepare_parameters.items())
        return port, port

    def create_router(self, *args, **kwargs):
        if self.routing == 'ordered':
            from luggage_planning.joint_operation.aperture import ApertureRouter
            return ApertureRouter(*args, **kwargs)
        from luggage_planning.joint_operation.aperture_guidance import ApertureGuidedRouter
        return ApertureGuidedRouter(*args, **kwargs)
