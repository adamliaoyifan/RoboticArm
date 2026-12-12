import subprocess,sys,tempfile,unittest
from types import SimpleNamespace
from pathlib import Path
from online_session import validate_planner_execution
class MoveItSelectionTests(unittest.TestCase):
 def test_recorded_observation_execute_is_rejected_before_output_or_device_work(self):
  with tempfile.TemporaryDirectory() as temp:
   output=Path(temp)/'must-not-exist'
   result=subprocess.run([sys.executable,str(Path(__file__).with_name('online_session.py')),'--planner-backend','moveit','--execution','native','--native-backend','servoj_replay','--execute','--observation',temp,'--output',str(output)],capture_output=True,text=True)
   self.assertNotEqual(result.returncode,0)
   self.assertIn('Real execution requires a fresh observation',result.stderr)
   self.assertFalse(output.exists())
 def test_moveit_accepts_existing_servoj_execution_contract(self):
  args=SimpleNamespace(planner_backend='moveit',execute=True,execution='native',native_backend='servoj_replay')
  validate_planner_execution(args,{'task_mode':'stacked14'})
 def test_moveit_rejects_other_executors(self):
  for execution,backend in [('servoj','servoj_replay'),('native','native'),('native','movej_chain')]:
   with self.subTest(execution=execution,backend=backend),self.assertRaisesRegex(ValueError,'servoj_replay'):
    validate_planner_execution(SimpleNamespace(planner_backend='moveit',execute=True,execution=execution,native_backend=backend),{'task_mode':'stacked14'})
 def test_moveit_rejects_unimplemented_task(self):
  with self.assertRaisesRegex(ValueError,'stacked14'):
   validate_planner_execution(SimpleNamespace(planner_backend='moveit'),{'task_mode':'upright'})
 def test_concurrent_offline_sessions_reserve_distinct_domains(self):
  from moveit_bridge import reserve_domain
  a,first=reserve_domain()
  try:
   b,second=reserve_domain()
   try:self.assertNotEqual(a,b)
   finally:second.close()
  finally:first.close()
if __name__=='__main__':unittest.main()
