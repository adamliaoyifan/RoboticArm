"""M7 real subprocess and ROS service timeout, with installed transport code."""
import os
from pathlib import Path
import signal
import subprocess
import time
import pytest
import rclpy
from luggage_msgs.srv import ValidateRouteV2
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.native_runtime import call_until


def test_m7_hanging_cpp_rpc_is_reaped(tmp_path):
    prefix=Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix,tmp_path/'core') as core:
        os.kill(core.process.pid,signal.SIGSTOP)
        start=time.monotonic()
        with pytest.raises(TimeoutError,match='CORE_DEADLINE'):
            core.call({'operation':'never_completes'},deadline=start+.1)
        assert core.process.poll() is not None
        assert time.monotonic()-start<.8


def test_m7_real_ros_hang_abandons_request_and_stops_work(tmp_path):
    log=(tmp_path/'service.log').open('w')
    child=subprocess.Popen(['/usr/bin/python3',str(Path(__file__).with_name('hanging_certificate_fixture.py')),str(tmp_path)],
                           stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('mvp_deadline_test')
    client=node.create_client(ValidateRouteV2,'/mvp_deadline_fixture')
    try:
        assert client.wait_for_service(timeout_sec=10.)
        stopped=[]
        def cancel():
            os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=.1);stopped.append(True)
        start=time.monotonic()
        with pytest.raises(TimeoutError,match='CERTIFICATION_DEADLINE'):
            call_until(node,client,ValidateRouteV2.Request(request_id='must-not-be-adopted'),
                       timeout_s=.3,alive=lambda:child.poll() is None,cancel_work=cancel)
        elapsed=time.monotonic()-start
        assert (tmp_path/'entered').read_text()=='must-not-be-adopted'
        assert stopped==[True] and child.poll() is not None
        assert len(client._pending_requests)==0 and elapsed<.5
    finally:
        if child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait()
        node.destroy_node();rclpy.shutdown();log.close()
