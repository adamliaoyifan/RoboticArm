"""G0 positive/negative installed startup, identity, discovery and teardown."""
import json
import os
from pathlib import Path
import subprocess
import pytest
import rclpy
from luggage_msgs.srv import ValidateRouteV2
from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.runtime_identity import verify_runtime

ROOT = Path(__file__).resolve().parents[3]
BASE=Path('/tmp/elfin-planning-demand-v2/install-p0a-closed')
PREFIX=ROOT/'install-cpp-joint-mvp'


def test_g0_installed_prefixes_and_mixed_prefix_refusal():
    receipt=verify_runtime(BASE,PREFIX)
    assert receipt['prefixes']['luggage_planning']==str(BASE/'luggage_planning')
    with pytest.raises(ValueError,match='AMENT_PREFIX_MISMATCH'):
        verify_runtime(BASE,ROOT/'missing-overlay')


@pytest.mark.parametrize('mutation',['matrix','prefix','domain','effective_domain'])
def test_g0_cli_rejects_identity_profile_before_start(tmp_path,mutation):
    matrix=ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json'
    if mutation=='matrix':
        value=json.loads(matrix.read_text());first=next(iter(value['files'].values()));first['sha256']='0'*64
        matrix=tmp_path/'bad-matrix.json';matrix.write_text(json.dumps(value))
    output=tmp_path/'result';env=os.environ.copy()
    if mutation=='effective_domain':env['ROS_DOMAIN_ID']='225'
    command=[str(PREFIX/'luggage_decision_core/lib/luggage_decision_core/cpp_joint_shadow'),
             '--matrix',str(matrix),'--phase','readiness','--motion-rehearsal','--evidence',str(output),
             '--baseline-prefix',str(BASE),'--candidate-prefix',str(PREFIX if mutation!='prefix' else tmp_path),
             '--domain','225' if mutation=='domain' else '224','--cpus','10','11']
    result=subprocess.run(command,env=env,capture_output=True,text=True,timeout=15.)
    assert result.returncode==2
    verdict=json.loads((output/'result.json').read_text())
    assert verdict['verdict']=='BLOCKED'
    expected={'matrix':'FROZEN_INPUT_HASH_MISMATCH','prefix':'AMENT_PREFIX_MISMATCH',
              'domain':'FROZEN_EXECUTION_PROFILE_MISMATCH','effective_domain':'EFFECTIVE_EXECUTION_PROFILE_MISMATCH'}
    assert expected[mutation] in verdict['reasons'][0]
    assert not (output/'motion').exists()


def test_g0_cpp_startup_shutdown_and_bad_model_cleanup(tmp_path):
    with CoreClient(PREFIX,tmp_path/'healthy') as core:
        assert core.ready['ready'];pid=core.process.pid
    assert not Path('/proc',str(pid)).exists()
    assert json.loads((tmp_path/'healthy/teardown.json').read_text())['all_exited']
    assert (tmp_path/'healthy/ready.json').exists() and (tmp_path/'healthy/end.json').exists()
    bad=tmp_path/'invalid.urdf';bad.write_text('<not-a-robot/>')
    failed=CoreClient(PREFIX,tmp_path/'failed',urdf=bad,srdf=bad,startup_timeout_s=1.)
    with pytest.raises(RuntimeError):
        with failed:pass
    assert failed.process.poll() is not None and failed.log.closed


def test_g0_missing_service_is_not_ready():
    # The healthy discovery path is exercised by the full six-leg rehearsal.
    rclpy.init();node=rclpy.create_node('mvp_absent_discovery_control')
    try:
        client=node.create_client(ValidateRouteV2,'/mvp_definitely_absent_certificate')
        assert not client.wait_for_service(timeout_sec=.1)
    finally:
        node.destroy_node();rclpy.shutdown()
