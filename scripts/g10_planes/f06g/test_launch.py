"""Evaluate actual G10 launch parameters and start only the isolated study service."""
import json
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic

import rclpy
import yaml
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from luggage_msgs.srv import PrepareStudy
from luggage_planning.deploy import hardware_packing_launch
from test_hardware_packing_launch import context, launch_module


def test_g10_launch(tmp_path,monkeypatch):
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='169'
    prescan = Path.home()/'robotarm_bags/g10-prescan-20261215-1759'
    output = subprocess.check_output(['deployment_ws/scripts/acceptance.sh','g10',str(prescan),
        '--plane-study','--dry-run'],text=True)
    settings = json.loads(output.split('hardware_packing.launch.py ',1)[1])
    assert settings['plan_only']=='true' and settings['start_executor']=='false'
    module = launch_module()
    ctx = context(tmp_path)
    ctx.launch_configurations.update(settings)
    original = hardware_packing_launch.Node
    monkeypatch.setattr(hardware_packing_launch,'Node',lambda **kwargs:kwargs)

    def composition(name,enabled):
        run = str(tmp_path/name)
        monkeypatch.setenv('G10_STUDY_RUN',run if enabled else '')
        ctx.launch_configurations['operation_run_dir']=run
        return [n for n in module._frame_nodes(ctx) if n.get('executable')=='/usr/bin/python3']

    assert not composition('default',False)
    [study] = composition('enabled',True)
    original(**study)
    params = {}
    for layer in evaluate_parameters(LaunchContext(), normalize_parameters(study['parameters'])):
        params.update(layer)
    assert params['pickup_policy']=='g10' and params['use_sim_time'] is False
    assert Path(params['evidence_dir'])==tmp_path/'enabled/plane-study'
    parameters=tmp_path/'study.yaml'
    parameters.write_text(yaml.safe_dump(dict(plane_study=dict(ros__parameters=params))))
    rclpy.init(args=[])
    probe = rclpy.create_node('g10_launch_test')
    client = probe.create_client(PrepareStudy,'/g10/study/prepare')
    assert not client.service_is_ready()
    with (tmp_path/'child.log').open('w') as log:
        process=subprocess.Popen([study['executable'],*study['arguments'],'--ros-args',
                                  '--params-file',str(parameters)],stdout=log,stderr=log)
        try:
            until = monotonic()+20
            while monotonic()<until and process.poll() is None and not client.wait_for_service(timeout_sec=.2):
                pass
            assert client.service_is_ready(), (tmp_path/'child.log').read_text()[-1200:]
            services = dict(probe.get_service_names_and_types_by_node('plane_study','/'))
            assert services['/g10/study/prepare']==['luggage_msgs/srv/PrepareStudy']
            assert not any(name.startswith('/joint_operation/') for name in services)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=2)
                    raise
            probe.destroy_node()
            rclpy.try_shutdown()
