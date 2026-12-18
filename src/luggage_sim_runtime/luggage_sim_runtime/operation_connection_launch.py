"""Translate profile strings once into frozen native/prepare selection."""
from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration


def _boolean(value):
    if type(value) is bool:
        return value
    if value in ('true', 'false'):
        return value == 'true'
    raise ValueError('BOOLEAN_CONNECTION_OPTION_REQUIRED')


def connection_selection(config):
    seed = config.get('operation_connection_random_seed', 0)
    if type(seed) is not int and not (isinstance(seed, str) and seed.isascii() and seed.isdecimal()):
        raise ValueError('INTEGER_CONNECTION_SEED_REQUIRED')
    return ConnectionConfiguration(
        backend=str(config.get('operation_connection_backend', 'legacy')),
        interface=str(config.get('operation_connection_interface', 'v2')),
        random_seed=int(seed),
        direct_check=_boolean(config.get('operation_connection_direct_check', True)),
        reuse_graph=_boolean(config.get('operation_connection_reuse_graph', False)),
        routing=str(config.get('operation_connection_routing', 'ordered')))
