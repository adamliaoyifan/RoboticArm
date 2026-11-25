import datetime,json,pathlib,subprocess,time
p=pathlib.Path(__file__).resolve().parent
r=json.loads((p/'run01.json').read_text())
t=time.monotonic()
with (p/'survey01.stdout.log').open('x') as out,(p/'survey01.stderr.log').open('x') as err:
 result=subprocess.run(r['argv'],cwd=r['cwd'],stdout=out,stderr=err)
r.update(exit_code=result.returncode,elapsed_s=time.monotonic()-t,finished_at=datetime.datetime.now().astimezone().isoformat())
(p/'run01_result.json').write_text(json.dumps(r,indent=2)+'\n')
print(json.dumps(dict(exit_code=result.returncode,elapsed_s=r['elapsed_s'])))
