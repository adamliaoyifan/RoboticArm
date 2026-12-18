import json
import pytest

import resource_probe as probe


def test_pid_birth_and_cpu_units():
    rows = [dict(t=0.,gpu=0,procs={'1/a':[1,0,0], '2/a':[1,0,0]}),
            dict(t=.1,gpu=10,procs={'1/b':[99,0,0], '2/a':[1.2,0,0]})]
    measured = probe.stats(rows)
    assert measured['cpu_pct']==pytest.approx(200)
    assert measured['board_pct']==5


def test_reject_empty():
    with pytest.raises(ValueError):
        probe.stats([])


def test_no_false_pass(tmp_path):
    d = tmp_path/'run'
    assert probe.run(d,['/usr/bin/sleep','.6'],True)==0
    assert probe.replay(d)['capture_ok']
    trace = d/'samples.jsonl'
    trace.write_text(''.join(trace.read_text().splitlines(True)[:2]))
    assert not probe.replay(d)['capture_ok']


def test_exposure_requires_matching_state(tmp_path):
    state = dict(seq=1,epoch=1,received_ns=100,sim_ns=1,
                 arrival={'generation':1},phase='HELD')
    (tmp_path/'steps.jsonl').write_text(json.dumps(state))
    frame = dict(epoch=2,seq=1,frame_seq=1,exposure_ns=1,published_ns=200)
    (tmp_path/'camera.jsonl').write_text(json.dumps(frame))
    with pytest.raises(ValueError,match='exposure'):
        probe.world_metrics(tmp_path,[dict(t=1)])


def test_isolated_worker_receives_only_its_own_environment(tmp_path):
    folder = tmp_path/'worker'
    code=probe.run(folder,['/usr/bin/env'],False,env={'SIM_WORKER':'isolated'})
    assert code==0
    assert (folder/'console.log').read_text()=='SIM_WORKER=isolated\n'
