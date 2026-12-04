"""Adapt frozen simulation launch fields to the shared map consumer contract."""
from luggage_planning.joint_operation.map_inputs import operation_consumer_parameters


def driver_map_parameters(launch):
    return operation_consumer_parameters(
        search_mode=launch['resolved'].get('operation_search_mode', 'legacy'),
        map_owner=launch['map_owner'])
