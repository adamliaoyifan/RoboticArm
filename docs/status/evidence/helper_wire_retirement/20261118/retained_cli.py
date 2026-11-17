"""Import installed legacy clients through their CLI, stopping at argparse help."""
import json
from pathlib import Path
import subprocess
import sys

root=Path(__file__).resolve().parents[5]
evidence=Path(__file__).resolve().parent
prefix=Path(json.loads((evidence/'private_paths.json').read_text())['prefix'])
code = """import runpy,sys
from pathlib import Path
import rclpy

def refuse_init(*args,**kwargs):
    raise RuntimeError('unexpected ROS initialization in help')
rclpy.init=refuse_init
path=Path(sys.argv[1])
sys.path.insert(0,str(path.parent))
sys.argv=[str(path),'--help']
runpy.run_path(str(path),run_name='__main__')
"""
rows=[]
for name in ('pick_retreat_eval_driver.py','place_smoke_driver.py','place_only_eval_driver.py'):
    path=prefix/'luggage_gazebo/lib/luggage_gazebo'/name
    source=root/'src/luggage_gazebo/scripts'/name
    assert source.read_bytes()==path.read_bytes()
    result=subprocess.run([sys.executable,'-c',code,str(path)],capture_output=True,text=True,timeout=15)
    (evidence/(name+'.help.log')).write_text(result.stdout+result.stderr)
    assert result.returncode==0, (name,result.returncode,result.stderr)
    assert 'usage:' in result.stdout
    rows.append(dict(tool=name,path=str(path),exit_code=result.returncode,ros_initialization='blocked_by_guard'))
(evidence/'retained_cli_results.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows))
