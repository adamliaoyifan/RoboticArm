#!/usr/bin/env python3
"""Read-only current-scene SelectPlacePathV2 service; no segmented route engine."""
import sys
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from luggage_msgs.srv import SelectPlacePathV2
from luggage_description.scene_tf_config_utils import load_scene_tf_config, resolve_scene_tf_config_path


class TrajectorySelectorNode(Node):
    def __init__(self):
        super().__init__('trajectory_selector')
        if self.declare_parameter('enable_legacy_interfaces', False).value:
            raise ValueError('LEGACY_SEGMENTED_ROUTING_RETIRED')
        path = self.declare_parameter('scene_tf_config', '').value or resolve_scene_tf_config_path()
        self._scene = load_scene_tf_config(path)
        self._frame_runtime = None
        self.declare_parameter('frame_runtime', False)
        self.declare_parameter('frame_identity_json', '')
        self.declare_parameter('frame_peers', '')
        if self.get_parameter('frame_runtime').value:
            from luggage_description.ros_frame_bindings.runtime import node_runtime_from_params
            self._frame_runtime = node_runtime_from_params(self,
                resolved_config={'scene_tf_config': str(path), 'atlas_enabled': False},
                modules=[(sys.modules['__main__'], 'module', 'application')],
                package_names=['luggage_planning'])
        self._service_group = MutuallyExclusiveCallbackGroup()
        self.create_service(SelectPlacePathV2, '/trajectory_selector/select_place_path_v2',
                            self._select_v2, callback_group=self._service_group)

    def _select_v2(self, request, response):
        try:
            if getattr(self, '_frame_runtime', None) is not None:
                self._frame_runtime.admit_request(request.request_id,
                    endpoint='/trajectory_selector/select_place_path_v2')
            if not hasattr(self, '_independent_select'):
                from luggage_planning.isolated_pick.evidence import PickBoundaryEvidence
                from luggage_planning.standalone.select import IndependentSelectService
                self.declare_parameter('independent_select_evidence_dir', '')
                recorder = PickBoundaryEvidence(str(self.get_parameter('independent_select_evidence_dir').value))
                self._independent_select = IndependentSelectService(self, self._scene, record=recorder)
            return self._independent_select.handle(request, response)
        except Exception as error:
            response.success = False
            response.reason_code = str(error)
            return response


def main():
    rclpy.init()
    from rclpy.executors import MultiThreadedExecutor

    node = TrajectorySelectorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
