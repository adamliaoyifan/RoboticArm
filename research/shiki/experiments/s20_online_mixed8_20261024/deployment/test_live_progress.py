import json
import tempfile
import unittest
from pathlib import Path
from live_progress import LiveProgress,read_task

class ProgressTests(unittest.TestCase):
 def test_stage_timing_and_finish_are_published_without_commands(self):
  with tempfile.TemporaryDirectory() as tmp:
   out=Path(tmp)/'run_test';out.mkdir();pointer=Path(tmp)/'pointer.json'
   p=LiveProgress(out,pointer,execute=False,device_root=tmp)
   p.message('[2/2] Preflighting complete stacked14 pick/flip/place/return')
   p.timing(2,dict(preflight_wall_s=12.3,top_level=dict(parts=[])))
   state=read_task(pointer)
   self.assertEqual(state['phase'],'preflight');self.assertEqual(state['round'],2)
   self.assertEqual(state['timings']['2']['preflight_wall_s'],12.3)
   p.finish(dict(completed_hardware_cycles=0,completed_offline_previews=2))
   self.assertEqual(read_task(pointer)['status'],'completed')
 def test_execution_event_and_incomplete_last_line_are_handled(self):
  with tempfile.TemporaryDirectory() as tmp:
   out=Path(tmp)/'run_test';out.mkdir();pointer=Path(tmp)/'pointer.json'
   p=LiveProgress(out,pointer,execute=True,device_root=tmp)
   p.message('[1/2] Executing place, release and empty return')
   events=Path(tmp)/'runs/run_test/round_1/place_execution/events.jsonl';events.parent.mkdir(parents=True)
   events.write_text(json.dumps(dict(event='operation_start',operation=dict(name='place')))+'\n{')
   self.assertEqual(read_task(pointer)['execution']['operation']['name'],'place')
 def test_missing_status_is_idle_and_failure_is_explicit(self):
  with tempfile.TemporaryDirectory() as tmp:
   pointer=Path(tmp)/'pointer.json';self.assertEqual(read_task(pointer)['status'],'idle')
   p=LiveProgress(Path(tmp)/'run',pointer)
   p.message('STOPPED: test error')
   self.assertEqual(read_task(pointer)['status'],'failed')

if __name__=='__main__':unittest.main()
