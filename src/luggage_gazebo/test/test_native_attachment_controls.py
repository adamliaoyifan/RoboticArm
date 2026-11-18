"""Real installed native CLI, synthetic entity graph; not a physics simulation."""
import json
import os
from pathlib import Path
import subprocess
import time
import uuid
import pytest
from ament_index_python.packages import get_package_prefix


@pytest.fixture(scope='module')
def peer(tmp_path_factory):
    build = tmp_path_factory.mktemp('attachment-peer')
    source = Path(__file__).with_name('native_attachment_controls')
    for command in (['cmake','-S',str(source),'-B',str(build)],
                    ['cmake','--build',str(build),'-j2']):
        result = subprocess.run(command,capture_output=True,text=True,timeout=90)
        (build/('configure.log' if '-S' in command else 'compile.log')).write_text(result.stdout+result.stderr)
        assert result.returncode == 0, result.stderr
    return build/'attachment_control_peer'


@pytest.mark.parametrize('mode,reason,injections', [
    ('healthy', 'NATIVE_JOINT_attach_CONFIRMED', 1),
    ('late', 'NATIVE_JOINT_attach_CONFIRMED', 1),
    ('absent', 'RECONCILIATION_DEADLINE', 0),
    ('duplicate', 'DUPLICATE_CHILD_JOINT', 0),
    ('wrong_parent', 'CONFLICTING_CHILD_JOINT', 0),
    ('identity_drift', 'ENTITY_IDENTITY_CHANGED', 1),
    ('forged_topic', 'RECONCILIATION_DEADLINE', 1),
    ('missing_state', 'RECONCILIATION_DEADLINE', 0),
])
def test_installed_native_boundary(peer,tmp_path,mode,reason,injections):
    env = dict(os.environ,IGN_PARTITION='attachment_control_'+uuid.uuid4().hex)
    events=tmp_path/'peer_events';ready=tmp_path/'ready'
    output=tmp_path/'native';output.mkdir()
    helper=Path(get_package_prefix('luggage_gazebo'))/'lib/luggage_gazebo/rigid_attachment_probe'
    with (tmp_path/'peer.log').open('w') as log:
        process=subprocess.Popen([str(peer),mode,str(events),str(ready)],env=env,stdout=log,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+5
            while not ready.exists():
                assert process.poll() is None and time.monotonic()<end
                time.sleep(.01)
            start=time.monotonic()
            result=subprocess.run([str(helper),'attach','control','robot','elfin_link6','box','4',str(output)],
                                  env=env,capture_output=True,text=True,timeout=5)
            (output/'process.json').write_text(json.dumps(dict(stdout=result.stdout,stderr=result.stderr,returncode=result.returncode)))
            verdict=json.loads(result.stdout)
            assert verdict['reason'] == reason
            assert verdict['success'] is (mode in ('healthy','late'))
            assert (result.returncode == 0) == verdict['success']
            assert time.monotonic()-start<4.5
            assert (events.read_text().count('injection') if events.exists() else 0)==injections
            if mode=='late': assert verdict['rpc_received'] is False
        finally:
            process.terminate();process.wait(timeout=5)
