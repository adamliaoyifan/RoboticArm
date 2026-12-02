"""Actual subprocess ownership, framing and terminal failure controls."""
import json
import subprocess
from pathlib import Path
import pytest
from luggage_gazebo.attachment_worker import AttachmentWorker


@pytest.fixture
def worker(tmp_path):
    helper=tmp_path/'helper'
    helper.write_text('''#!/usr/bin/python3
import json,sys,time
for line in sys.stdin:
 args=json.loads(line)
 if args[0]=='timeout':time.sleep(10)
 if args[0]=='exit':sys.exit(1)
 if args[0]=='invalid':print('invalid',flush=True);continue
 print(json.dumps(dict(success=args[0]!='refuse',echo=args)),flush=True)
''')
    helper.chmod(0o755)
    result=AttachmentWorker(helper,tmp_path)
    yield result
    result.close()


def test_commands_share_one_process_and_close_is_idempotent(worker):
    first=worker.run([worker.helper,'attach','box1'],timeout=2.)
    pid=worker.process.pid
    second=worker.run([worker.helper,'detach','box1'],timeout=2.)
    assert worker.process.pid==pid and worker.process.poll() is None
    assert json.loads(first.stdout)['echo']==['attach','box1']
    assert json.loads(second.stdout)['echo']==['detach','box1']
    worker.close();worker.close()
    assert worker.process.poll() is not None


@pytest.mark.parametrize('action,error',[('timeout',subprocess.TimeoutExpired),('exit',OSError),('invalid',ValueError)])
def test_uncertain_response_terminates_worker_without_replay(worker,action,error):
    with pytest.raises(error):worker.run([worker.helper,action],timeout=.1)
    pid=worker.process.pid
    assert worker.process.poll() is not None
    with pytest.raises(OSError,match='CLOSED'):worker.run([worker.helper,'attach'],timeout=1.)
    assert worker.process.pid==pid


def test_explicit_refusal_is_preserved_and_terminal(worker):
    result=worker.run([worker.helper,'refuse'],timeout=2.)
    assert result.returncode==1 and json.loads(result.stdout)['success'] is False
    assert worker.closed and worker.process.poll() is not None
