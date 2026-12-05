"""Preflight real pick, coupled flip, place and empty return before any pick IO.

Each candidate is checked by the actual deploy pick planner and shared place
planner. Output aliases preserve the existing compose/dispatch interface.
No controller connection is made.
"""
import argparse
import contextlib
import importlib
import traceback
import time
import json
from pathlib import Path
import subprocess
import sys
from current_profile import load_profile
from nominal_box_model import planning_box, uses_nominal_model, validate_centered_grasp, centered_grasp, planning_robot

HERE=Path(__file__).resolve().parent


def main(argv=None, runtime_pool=None):
    began=time.monotonic()
    from preflight_timing import phase_accounting, main_accounting
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('observation','grasp','snapshot','site-urdf','output'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--scene-state',type=Path)
    a=p.parse_args(argv);a.output.mkdir(parents=True,exist_ok=True)
    profile=load_profile()
    if profile['task_mode']!='stacked14':raise ValueError('Requires stacked14 profile')
    scene=json.loads(a.scene_state.read_text()) if a.scene_state else {}
    if len(scene.get('catalog',[]))>=2:raise ValueError('Both stack14 arrivals already committed')
    grasp=json.loads(a.grasp.read_text());selected=grasp['selected']
    observation=json.loads(a.observation.read_text())
    model=planning_box(observation['fitted'],profile,len(scene.get('catalog',[])))
    nominal=uses_nominal_model(profile)
    site_urdf=a.site_urdf
    extra_collisions=[]
    if nominal:
        site_urdf=a.output/'nominal_planning_robot.urdf'
        extra_collisions=planning_robot(a.site_urdf,site_urdf,profile)
        # Rebuild even for recorded observations: stale measured-size attachment
        # transforms must never be mixed with the declared nominal model.
        offset=(selected or {}).get('contact_offset_world_m',
            [0.,0.,profile['launch'].get('contact_offset_z_m',0.)])[2]
        grasp=centered_grasp(site_urdf,observation['fitted'],profile,len(scene.get('catalog',[])),offset)
        selected=grasp['selected']
        (a.output/'nominal_grasp.json').write_text(json.dumps(grasp,indent=2))
    choices=[selected]+grasp.get('candidates',[])
    unique=[];seen=set()
    for c in choices:
        if c is None:continue
        key=json.dumps(c['T_world_tcp'])
        eligible=(validate_centered_grasp(c,model['top_center_world_m']) if nominal else
                  c.get('full_envelope_fits',False) and c.get('contact_plate_fits',False))
        if key not in seen and eligible:
            unique.append(c);seen.add(key)
    report=dict(success=False,task_mode='stacked14',effective_profile=profile,
                planning_robot=str(site_urdf),added_collision_links=extra_collisions,
                nominal_planning_model=model.get('nominal_planning_model'),
                grasp_filter='observed centred suction pose; full-envelope and size-based plate-fit are diagnostic; full 3D CAD paths required' if nominal else 'full envelope and contact plate fit',
                selection='first complete feasible deploy pick/place/return in perception preference order',attempts=[])
    report['grasp_preparation_s']=time.monotonic()-began
    for index,candidate in enumerate(unique):
        folder=a.output/f'grasp_{index:02d}';folder.mkdir()
        chosen=folder/'grasp.json';chosen.write_text(json.dumps(dict(grasp,selected=candidate),indent=2))
        row=dict(candidate=index);report['attempts'].append(row)
        common=['--observation',str(a.observation),'--grasp',str(chosen),'--site-urdf',str(site_urdf)]
        if a.scene_state:common+=['--scene-state',str(a.scene_state)]
        for phase,script in (('pick','prepare_observed_pick.py'),('place','prepare_observed_place.py')):
            command=[sys.executable,str(HERE/script),*common,'--output',str(folder/phase)]
            if phase=='pick':command+=['--snapshot',str(a.snapshot)]
            else:command+=['--pick-result',str(folder/'pick/result.json')]
            phase_began=time.monotonic()
            with (folder/(phase+'.log')).open('w') as log:
                if runtime_pool is None:
                    code=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT).returncode
                else:
                    code=0
                    with contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):
                        try:
                            importlib.import_module(script.removesuffix('.py')).main(command[2:],runtime_pool=runtime_pool)
                        except Exception:
                            traceback.print_exc();code=1
            result_path=folder/phase/'result.json'
            result=json.loads(result_path.read_text()) if result_path.exists() else {}
            row[phase]=dict(success=bool(result.get('success')),error=result.get('error') if result else f'No result.json; see {folder/phase}.log',exit_code=code,wall_s=time.monotonic()-phase_began)
            row[phase]['timing_s']=phase_accounting(phase,result,row[phase]['wall_s'])
            if code or not result.get('success'):break
        else:
            # Keep original absolute paths in reports valid; expose selected folders
            # through aliases rather than copying results with stale embedded paths.
            for phase in ('pick','place'):
                (a.output/phase).symlink_to((folder/phase).resolve(),target_is_directory=True)
            report.update(success=True,selected_candidate=index)
        report['timing']=main_accounting(report,time.monotonic()-began)
        (a.output/'preflight.json').write_text(json.dumps(report,indent=2))
        if report['success']:break
    report['timing']=main_accounting(report,time.monotonic()-began)
    if not unique:
        report['error']='No valid centred observed-top grasp candidates' if nominal else 'No full-envelope grasp candidates'
    (a.output/'preflight.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report))
    if not report['success']:raise RuntimeError('No complete stack14 deploy cycle; see preflight.json and grasp_*/{pick,place}/result.json')


if __name__=='__main__':
    if '--serve' in sys.argv:
        serve_parser=argparse.ArgumentParser()
        serve_parser.add_argument('--serve',action='store_true')
        serve_parser.add_argument('--response-fd',type=int,required=True)
        from planning_session import serve
        serve(serve_parser.parse_args().response_fd)
    else:
        main()
