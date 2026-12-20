"""Atomic, read-only dashboard telemetry; never issues hardware commands."""
import json
import os
from pathlib import Path
import re
import time

PHASES={
 'Returning to observation pose':('observation_return','返回观察位'),
 'Acquiring current RGB-D and fitting box':('perception','采集 RGB-D 并拟合箱体'),
 'Loading recorded RGB-D/box fit':('perception','读取离线观测'),
 'Preflighting complete':('preflight','完整轨迹规划与预检'),
 'Executing contact, vacuum':('pick','执行接触、吸取与抬升'),
 'Executing place, release':('place','执行放置、释放与返回'),
 'Hardware cycle completed':('round_done','本轮实机任务完成'),
 'Offline preparation completed':('round_done','本轮离线预演完成'),
}

def atomic_json(path,value):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 temporary=path.with_name(path.name+f'.{os.getpid()}.tmp')
 temporary.write_text(json.dumps(value,ensure_ascii=False),encoding='utf-8')
 os.replace(temporary,path)

class LiveProgress:
 def __init__(self,output,pointer,**metadata):
  self.path=Path(output)/'live_status.json'
  self.state=dict(metadata,run_id=Path(output).name,output=str(output),pid=os.getpid(),
                  started_unix_s=time.time(),phase='starting',phase_label='任务启动中',
                  phase_started_unix_s=time.time(),round=0,status='running',logs=[],timings={})
  self.save();atomic_json(pointer,dict(status_path=str(self.path)))
 def save(self):
  self.state['updated_unix_s']=time.time()
  try:atomic_json(self.path,self.state)
  except OSError:pass  # Telemetry never changes robot sequencing.
 def message(self,message):
  self.state['logs']=(self.state['logs']+[dict(time_unix_s=time.time(),text=message)])[-100:]
  match=re.match(r'^\[(\d+)/(\d+)\] (.*)',message)
  if match:
   self.state['round']=int(match[1]);self.state['total_rounds']=int(match[2]);text=match[3]
   for prefix,(phase,label) in PHASES.items():
    if text.startswith(prefix):
     self.state.update(phase=phase,phase_label=label,phase_started_unix_s=time.time());break
  if message.startswith('STOPPED:'):
   self.state.update(status='failed',error=message[8:],phase_label='任务已停止')
  self.save()
 def timing(self,index,details):
  self.state['timings'][str(index)]=details;self.save()
 def finish(self,report):
  self.state.update(status='failed' if report.get('error') else 'completed',
                    phase_label='任务失败停止' if report.get('error') else '任务完成',
                    error=report.get('error'),finished_unix_s=time.time(),
                    completed_hardware_cycles=report['completed_hardware_cycles'],
                    completed_offline_previews=report['completed_offline_previews'])
  self.save()

def read_task(pointer):
 try:
  path=Path(json.loads(Path(pointer).read_text())['status_path'])
  state=json.loads(path.read_text())
 except (OSError,ValueError,KeyError):return dict(status='idle',phase_label='尚无任务记录')
 state['phase_elapsed_s']=max(0.,state.get('finished_unix_s',time.time())-state['phase_started_unix_s'])
 state['telemetry_age_s']=max(0.,time.time()-state['updated_unix_s'])
 # Distinguish a terminated coordinator from a long, healthy planning call.
 if state['status']=='running':
  try:os.kill(state['pid'],0)
  except ProcessLookupError:state.update(status='interrupted',phase_label='任务进程已退出（上次记录）')
  except PermissionError:pass
 if state.get('phase') in ('pick','place','observation_return') and state['status']=='running':
  role={'pick':'pick_execution','place':'place_execution','observation_return':'observation_return_execution'}[state['phase']]
  events=Path(state['device_root'])/'runs'/state['run_id']/f"round_{state['round']}"/role/'events.jsonl'
  try:
   with events.open('rb') as stream:
    stream.seek(0,2);size=stream.tell();stream.seek(max(0,size-65536))
    if size>65536:stream.readline()
    rows=[]
    for line in stream:
     try:rows.append(json.loads(line))
     except ValueError:pass
   operation=None;waiting=None
   for row in rows:
    if row['event']=='operation_start':operation=row['operation'];waiting=None
    elif row['event']=='operator_confirmation_requested':waiting=row.get('message')
    elif row['event']=='operator_confirmed':waiting=None
   state['execution']=dict(operation=operation,waiting_confirmation=waiting,
                           last_event=rows[-1] if rows else None)
  except OSError:pass
 return state
