"""Read the same immutable support contract in Prepare and Execute."""
from rcl_interfaces.msg import ParameterDescriptor

from luggage_description.operation_defaults import support_thresholds_from_json
from luggage_packing.continuous_support import CONTINUOUS, support_settings


def node_support_settings(node, backend):
    def fixed(name):
        if node.has_parameter(name):
            return node.get_parameter(name).value
        return node.declare_parameter(name, '', ParameterDescriptor(read_only=True)).value

    policy = fixed('support_policy')
    text = fixed('support_thresholds_json')
    if policy == '' and text == '':
        settings = support_settings()
    else:
        settings = support_settings(policy, support_thresholds_from_json(policy, text))
    if settings['support_policy'] == CONTINUOUS:
        if node.get_parameter('use_sim_time').value is not True:
            raise ValueError('CONTINUOUS_SUPPORT_SIMULATION_ONLY')
        if backend != 'observer':
            raise ValueError('CONTINUOUS_SUPPORT_REQUIRES_OBSERVER')
    return settings


def require_support_elevation(settings, port):
    if settings['support_policy'] == CONTINUOUS and hasattr(port, 'config'):
        stats = getattr(port.config, 'elevation_stats', None)
        if getattr(stats, 'enabled', False) is not True:
            raise ValueError('CONTINUOUS_SUPPORT_REQUIRES_ELEVATION_STATS')
