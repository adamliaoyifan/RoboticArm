from pathlib import Path
import subprocess
import pytest
from luggage_planning.trajectory_postprocess.native_worker import FrozenPostprocessInput, NativePostprocessWorker


def fixture():
    return FrozenPostprocessInput('xml','srdf',b'scene',(b'constraints',),b'seed',(),.1,.1)


def test_missing_or_mutable_span_evidence_refused():
    with pytest.raises(ValueError):
        FrozenPostprocessInput('xml','srdf',b'scene',[],b'seed',(),.1,.1)
    with pytest.raises(ValueError):
        FrozenPostprocessInput('xml','srdf',b'scene',(),b'seed',(),.1,.1)


def test_deadline_kills_compute_only_and_records_inputs(monkeypatch,tmp_path):
    import luggage_planning.trajectory_postprocess.native_worker as module
    clock=[0.];killed=[];records=[]
    class Process:
        returncode=None
        def poll(self):return self.returncode
        def wait(self,timeout=None):
            if timeout is not None:
                clock[0]=11.;raise subprocess.TimeoutExpired('worker',timeout)
            return self.returncode
        def kill(self):killed.append(True);self.returncode=-9
    monkeypatch.setattr(module.subprocess,'Popen',lambda *a,**kw:Process())
    worker=NativePostprocessWorker('/bin/false',scratch_directory=tmp_path,
        recorder=lambda name,data:records.append(name),clock=lambda:clock[0])
    with pytest.raises(TimeoutError):worker.generate(fixture(),deadline=10.,cancelled=lambda:False)
    assert killed==[True]
    assert 'postprocess_input_span_0.cdr' in records and 'postprocess_stderr' in records
    assert not list(tmp_path.iterdir())


def test_cancellation_before_launch_does_no_work(tmp_path):
    worker=NativePostprocessWorker('/bin/false',scratch_directory=tmp_path,
        recorder=lambda *args:pytest.fail('no evidence manufactured without dispatch'),clock=lambda:0.)
    assert worker.generate(fixture(),deadline=10.,cancelled=lambda:True) is None
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('cap,deadline,expected', [(10.,150.,10.), (120.,150.,120.), (120.,35.,35.)])
def test_configured_generation_allowance_reaches_worker(monkeypatch,tmp_path,cap,deadline,expected):
    import luggage_planning.trajectory_postprocess.native_worker as module
    records={}
    class Process:
        returncode=0
        def poll(self):return 0
    def launch(command,**kwargs):
        Path(command[-1]).write_bytes(b'candidate')
        return Process()
    monkeypatch.setattr(module.subprocess,'Popen',launch)
    worker=NativePostprocessWorker('/bin/false',scratch_directory=tmp_path,
        recorder=lambda name,data:records.__setitem__(name,data),clock=lambda:0.,generation_cap_s=cap)
    assert worker.generate(fixture(),deadline=deadline,cancelled=lambda:False)==b'candidate'
    assert float(records['postprocess_input_config.txt'].split()[0])==expected


@pytest.mark.parametrize('cap', [0.,-1.,float('inf'),float('nan'),601.])
def test_invalid_generation_allowance_refused(tmp_path,cap):
    with pytest.raises(ValueError,match='INVALID_GENERATION_CAP'):
        NativePostprocessWorker('/bin/false',scratch_directory=tmp_path,recorder=lambda *a:None,generation_cap_s=cap)
