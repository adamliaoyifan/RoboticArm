"""Exit races do not fabricate process boundaries or hide live audit failures."""
import json
import os
from pathlib import Path
import pytest
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools import core_client


def prefix():return Path(get_package_prefix('luggage_decision_core')).parent


@pytest.mark.parametrize('error_type',[FileNotFoundError,ProcessLookupError,PermissionError])
def test_actual_child_exits_during_end_boundary_capture(tmp_path,monkeypatch,error_type):
    original=core_client.process_snapshot
    with core_client.CoreClient(prefix(),tmp_path/'core') as core:
        def exiting_snapshot(pid):
            if pid!=core.process.pid:return original(pid)
            assert core.process.poll() is None
            # EOF makes the installed CLI exit normally while capture is active.
            core.process.stdin.close();core.process.wait(timeout=1.)
            raise error_type('proc boundary disappeared')
        monkeypatch.setattr(core_client,'process_snapshot',exiting_snapshot)
    receipt=json.loads((core.folder/'teardown.json').read_text())
    assert receipt['all_exited'] and receipt['exit_code']==0
    assert not receipt['end_boundary_available'] and not (core.folder/'end.json').exists()
    assert receipt['end_boundary_unavailable_reason'].startswith('PROCESS_EXITED_DURING_END_CAPTURE:'+error_type.__name__)
    assert core.log.closed and core.process.stdout.closed


@pytest.mark.parametrize('error',[PermissionError('live proc access denied'),RuntimeError('FORBIDDEN_RUNTIME_PATH')])
def test_live_boundary_error_propagates_after_child_is_reaped(tmp_path,monkeypatch,error):
    original=core_client.process_snapshot
    with pytest.raises(type(error),match=str(error)):
        with core_client.CoreClient(prefix(),tmp_path/'core') as core:
            def failing_snapshot(pid):
                if pid!=core.process.pid:return original(pid)
                assert core.process.poll() is None
                raise error
            monkeypatch.setattr(core_client,'process_snapshot',failing_snapshot)
    receipt=json.loads((core.folder/'teardown.json').read_text())
    assert receipt['all_exited'] and not receipt['end_boundary_available']
    assert receipt['end_boundary_unavailable_reason'].startswith('END_CAPTURE_FAILED:')
    assert core.process.poll() is not None and core.log.closed


def test_actual_child_exits_between_capture_and_group_signal(tmp_path,monkeypatch):
    original=os.killpg
    with core_client.CoreClient(prefix(),tmp_path/'core') as core:
        def vanished_group(pid,sig):
            if pid!=core.process.pid:return original(pid,sig)
            core.process.stdin.close();core.process.wait(timeout=1.)
            raise ProcessLookupError('owned group exited before signal')
        monkeypatch.setattr(core_client.os,'killpg',vanished_group)
    receipt=json.loads((core.folder/'teardown.json').read_text())
    assert receipt['all_exited'] and receipt['end_boundary_available']
    assert receipt['exit_code']==0 and not receipt['end_boundary_unavailable_reason']
