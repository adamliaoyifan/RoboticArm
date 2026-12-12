"""Static checks for Orin perception_site launch and script (no ROS graph)."""

import stat
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
LAUNCH = PKG / "launch" / "perception_site.launch.py"
SCRIPT = PKG / "scripts" / "perception_site.sh"
HARDWARE_PICK = (
    PKG.parents[1] / "src" / "luggage_planning" / "launch" / "hardware_pick.launch.py"
)

SITE_TOPICS = (
    "/camera/d555/color/image_raw/compressed",
    "/camera/d555/aligned_depth_to_color/image_raw/compressed",
    "/livox/lidar",
    "/luggage/preprocessed/camera/depth/image",
    "/luggage/semantic/yolo_detections",
    "/luggage/semantic/overlay",
    "/luggage_detector/detect_luggage",
)


class PerceptionSiteLaunchTest(unittest.TestCase):
    def test_keeps_hardware_pick_topic_names(self):
        src = LAUNCH.read_text(encoding="utf-8")
        self.assertIn("d555_rgbd.launch.py", src)
        self.assertIn("mid360.launch.py", src)
        self.assertIn("/luggage/semantic/yolo_detections", src)
        self.assertNotIn('executable="trajectory_executor"', src)
        self.assertNotIn("hardware_pick.launch.py", src)
        for topic in SITE_TOPICS:
            self.assertIn(topic, src)

    def test_does_not_own_cps_or_rename_topics(self):
        src = LAUNCH.read_text(encoding="utf-8")
        self.assertNotIn("remappings=", src)
        self.assertNotIn("jazzy_real.launch.py", src)
        self.assertNotIn("motion_planner", src)
        self.assertIn('default_value="true"', src)
        self.assertIn('"start_d555"', src)
        self.assertIn('"start_mid360"', src)


class PerceptionSiteScriptTest(unittest.TestCase):
    def test_script_is_executable_and_lists_laptop_topics(self):
        self.assertTrue(SCRIPT.is_file(), SCRIPT)
        mode = SCRIPT.stat().st_mode
        self.assertTrue(mode & stat.S_IXUSR, SCRIPT)
        src = SCRIPT.read_text(encoding="utf-8")
        self.assertIn("perception_site.launch.py", src)
        self.assertIn("ROS_DOMAIN_ID", src)
        self.assertIn("LUGGAGE_CLIP_VENDOR_DIR", src)
        for topic in SITE_TOPICS:
            self.assertIn(topic, src)

    def test_hardware_pick_topic_contract_still_matches(self):
        pick = HARDWARE_PICK.read_text(encoding="utf-8")
        self.assertIn('default_value="waypoint"', pick)
        self.assertNotIn('default_value="servo_j"', pick)


if __name__ == "__main__":
    unittest.main()


def test_pickup_launch_matrix(monkeypatch):
    import runpy
    import launch_ros.actions
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from launch.utilities import perform_substitutions

    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    for entry, compressed, rate, mode in (
            (LAUNCH, None, 5., 'legacy'),
            (HARDWARE_PICK, 'true', 0., 'dynamic'),
            (HARDWARE_PICK, 'false', 0., 'dynamic'),
            (PKG / 'launch/orin_perception.launch.py', None, 0., 'dynamic')):
        context = LaunchContext()
        if compressed:
            context.launch_configurations['use_compressed'] = compressed
        module = runpy.run_path(str(entry))
        actions = module.get('_launch_description', module['generate_launch_description'])().entities
        for action in actions:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        include, = [item for item in actions if isinstance(item, IncludeLaunchDescription)
                    and 'preprocessor_config' in dict(item.launch_arguments)]
        assert include.condition.evaluate(context)
        context.launch_configurations['start_perception'] = 'false'
        assert not include.condition.evaluate(context)
        for key, val in include.launch_arguments:
            from launch.utilities import normalize_to_list_of_substitutions as normalize
            context.launch_configurations[perform_substitutions(context, normalize(key))] = (
                perform_substitutions(context, normalize(val)))
        graph = runpy.run_path(str(PKG / 'launch/pick_observe.launch.py'))
        params = {}
        for action in graph['generate_launch_description']().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
                continue
            for node in action.execute(context) if isinstance(action, OpaqueFunction) else [action]:
                params[node['name']] = evaluate_parameters(
                    context, normalize_parameters(node['parameters']))[-1]
        assert list(params) == ['sensor_preprocessor', 'semantic_segmenter',
                                'semantic_point_filter', 'luggage_detector']
        assert params['semantic_segmenter']['max_rate_hz'] == rate
        assert params['semantic_segmenter']['require_backend'] == 'yolo_world'
        assert params['semantic_segmenter']['publish_overlay']
        assert not params['semantic_segmenter']['workspace_accept_enabled']
        detector = params['luggage_detector']
        assert detector['pickup_evidence_dir'] == ''
        assert detector['top_surface_mode'] == mode and not detector['crop_to_workspace']
        assert detector['cloud_max_age_sec'] == (8. if 'orin_' in entry.name else 30.)
        pp = params['sensor_preprocessor']
        if compressed:
            assert pp['input.use_compressed'] == (compressed == 'true')
            for stream in ('color', 'depth'):
                assert pp[f'input.{stream}_image'].endswith('/compressed') == (compressed == 'true')
        else:
            assert 'input.use_compressed' not in pp


        context.launch_configurations.update({
            'pickup_mode': 'event', 'pickup_in_process': 'true',
            'pickup_compatibility_outputs': 'false'})
        actions = graph['generate_launch_description']().entities
        opaque, = [item for item in actions if isinstance(item, OpaqueFunction)]
        pipeline, = opaque.execute(context)
        assert pipeline['executable'] == 'pickup_pipeline_node.py'
        assert 'name' not in pipeline  # Do not remap all four ROS names.
        assert '--mirror' not in pipeline['arguments']
        def record_dir(node):
            return evaluate_parameters(
                context, normalize_parameters(node['parameters']))[-1]['pickup_evidence_dir']

        assert record_dir(pipeline) == ('auto' if entry.name == 'orin_perception.launch.py' else '')
        for root in ('disabled', '/tmp/pick recording'):
            context.launch_configurations['pickup_evidence_dir'] = root
            assert record_dir(opaque.execute(context)[0]) == root
        if compressed:
            assert pipeline['arguments'] == ['--d555', 'compressed' if compressed == 'true' else 'raw']
        context.launch_configurations['pickup_compatibility_outputs'] = 'true'
        assert '--mirror' in opaque.execute(context)[0]['arguments']
