"""Freeze concrete engineering commands before one fresh full-cycle case."""
import json
from pathlib import Path
import subprocess
import yaml
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/.cache/elfin-capacity-20261125')
prior=r.parents[2]/'uld_entry_survey/20261125/dispatch'
b=json.loads((prior/'dispatch_bundle.json').read_text())
profile=yaml.safe_load((prior/'input_profile.yaml').read_text())
profile['runtime']['operation_o_sources']='rgbd_lidar'
(r/'input_profile.yaml').write_text(yaml.safe_dump(profile,sort_keys=False))
(r/'recovery.json').write_bytes((prior/'recovery_simulation.json').read_bytes())
(r/'entry_survey.json').write_bytes((w/'scripts/production/config/entry_survey_v2.json').read_bytes())
commands={}
for name,previous in [('rehearsal','rehearsal'),('coverage1','survey')]:
 a=[v.replace(b['workspace'],str(w)) for v in b['commands'][previous]]
 if '--entry-survey-only' in a:a.remove('--entry-survey-only')
 for flag,value in [('--evidence',r/name),('--build-receipt',r/'build02/manifest.json'),
                    ('--profile-config',r/'input_profile.yaml'),
                    ('--pickup-recovery-config',r/'recovery.json'),
                    ('--entry-survey-config',r/'entry_survey.json')]:
  if flag in a:a[a.index(flag)+1]=str(value)
 if '--driver-timeout-s' in a:
  i=a.index('--driver-timeout-s');del a[i:i+2]
 commands[name]=a
(r/'commands01.json').write_text(json.dumps(dict(cwd=str(w),product_revision=subprocess.check_output(
 ['git','rev-parse','HEAD'],cwd=w,text=True).strip(),commands=commands,
 authority='direct user engineering execution, not independent acceptance',
 limits=dict(coverage1_units=1,scored_retries=0,rehearsal_wall_s=900,
             case_wall_s=3900,case_disk_bytes=64*1024**3,minimum_free_disk_bytes=84*1024**3,
             minimum_available_memory_bytes=20*1024**3)),indent=2)+'\n')
print(json.dumps(commands,indent=2))
