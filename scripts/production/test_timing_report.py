"""Clock accounting and the diagnostic CLI on a failed, incomplete run."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from timing_report import account, measured_travel


def test_nested_concurrent_and_failed_intervals_do_not_double_count():
    result=account([(1,8),(2,5),(6,10),(12,14)],0,15)
    assert result==dict(wall_s=15,covered_union_s=11,overlap_s=5,unassigned_s=4)
    with pytest.raises(ValueError,match='reversed'):
        account([(4,2)],0,10)


def test_named_raw_joint_winding_is_not_shortened():
    rows=[dict(kind='joints',names=['j6','j1'],positions=[0.,2.]),
          dict(kind='joints',names=['j1','j6'],positions=[1.,24.497])]
    assert measured_travel(rows)=={'j6':24.497,'j1':1.}


def test_official_cli_keeps_partial_failed_run_and_original_verdict(tmp_path):
    run=tmp_path/'run';run.mkdir()
    raw=json.dumps(dict(outcome='INCOMPLETE',started_monotonic_ns=0,
        finished_monotonic_ns=15_000_000_000,
        stages=[dict(begin=1,elapsed_s=7),dict(begin=2,elapsed_s=3),
                dict(begin=6,elapsed_s=4),dict(begin=12,elapsed_s=2)]))
    (run/'manifest.json').write_text(raw)
    output=tmp_path/'report.json'
    command=[sys.executable,str(Path(__file__).with_name('timing_report.py')),
        '--run',str(run),'--output',str(output)]
    completed=subprocess.run(command,capture_output=True,text=True,timeout=10)
    assert completed.returncode==0,completed.stderr
    report=json.loads(output.read_text())
    assert report['coverage']=='partial' and report['product_outcome']=='INCOMPLETE'
    assert report['run_host']['unassigned_s']==4
    assert set(report['missing'])=={'preparation boundary journal','passive runtime trace'}
    assert (run/'manifest.json').read_text()==raw
    # Refuse overwrite rather than silently replace an earlier diagnosis.
    assert subprocess.run(command,capture_output=True,timeout=10).returncode!=0
