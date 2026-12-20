"""Host-side online observation/planning and explicit Jetson motion dispatch.

Without --execute, prepare one current-box cycle only. Explicit execution runs
fresh per-arrival observations, overlaps place planning with pick preparation
and execution, and carries planned-pose occupancy into subsequent rounds.
"""
import argparse
import contextlib
import hashlib
import json
import os
import selectors
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tarfile
import time
from current_profile import load_profile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
REMOTE='/home/hku_reconova/pacake_loader/shiki'
REL='experiments/s20_online_mixed8_20261024/deployment'


def wait_for_observer_ready(observer,timeout_s=60.):
    with selectors.DefaultSelector() as selector:
        selector.register(observer.stdout,selectors.EVENT_READ)
        if not selector.select(timeout_s):
            raise RuntimeError('Perception worker startup timed out; see session.log; no session motion sent')
        line=observer.stdout.readline()
    if not line:
        raise RuntimeError('Perception worker exited before ready; see session.log and verify --device-root uses the current shiki deployment; no session motion sent')
    if json.loads(line).get('status')!='ready':
        raise RuntimeError('Perception worker readiness protocol mismatch; verify deployment versions')


def close_observer(observer):
    with contextlib.suppress(BrokenPipeError):
        observer.stdin.close()
    try:
        return observer.wait(timeout=8)
    except subprocess.TimeoutExpired:
        observer.terminate()
        return observer.wait(timeout=5)


def validate_planner_execution(args, profile):
    """Validate the execution contract before output, camera or SDK work."""
    if args.planner_backend != 'moveit':
        return
    if profile['task_mode'] != 'stacked14':
        raise ValueError('MoveIt backend currently supports stacked14 only')
    if args.execute and (args.execution != 'native' or args.native_backend != 'servoj_replay'):
        raise ValueError('MoveIt execution requires --execution native --native-backend servoj_replay')


def main():
    global REMOTE
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--rounds',type=int,default=4)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--planner-backend',choices=('custom','moveit'),default='custom')
    p.add_argument('--execution',choices=('servoj','native'),default='servoj')
    p.add_argument('--perception-target',choices=('luggage','any'),default='luggage',
        help='any accepts any YOLO class; use only with a single intended object in the pickup workspace')
    p.add_argument('--contact-offset-z-m',type=float,default=0.,
        help='Final contact world-Z offset; negative is downward, not force-controlled compression')
    p.add_argument('--vacuum-feedback',choices=('digital','operator'),default='digital',
        help='Operator mode is supervised and interactive; it does not infer pressure from DI0')
    p.add_argument('--native-speed-scale',type=float,default=1.,
        help='Native motion multiplier; does not shorten vacuum confirmation or planning')
    p.add_argument('--place-speed-scale',type=float,default=None,
        help='Speed scale applied only to the place execution dispatch (place + empty return)')
    p.add_argument('--return-speed-scale',type=float,default=None,
        help='Speed scale for the final empty-return stream only (faster: the tool is empty)')
    p.add_argument('--servo-head-taper-points',type=int,default=0,
        help='Passed to the bridge: source points at the head of every streamed '
             'trajectory that run at --servo-head-taper-scale; 0 disables')
    p.add_argument('--servo-head-taper-scale',type=float,default=.15,
        help='Passed to the bridge: absolute speed scale for the head taper region')
    p.add_argument('--native-backend',choices=('native','movej_chain','movej_quintic','servoj_replay'),default='native',
        help='native: MovePathJ upload; movej_chain: blended MoveJ bursts; '
             'movej_quintic: C2 quintic Hermite resampling then one blended MoveJ burst; '
             'servoj_replay: stream the source trajectory at 20 ms via PushServoJ')
    p.add_argument('--observation',type=Path,help='Offline replay of a captured input, never executable')
    p.add_argument('--preview-rounds',type=int,default=1,
        help='Offline only: repeat the recorded input to exercise accumulated occupancy')
    p.add_argument('--scene-state',type=Path)
    p.add_argument('--place-slow-stage',default=None)
    p.add_argument('--return-slow-stage',default=None)
    p.add_argument('--return-slow-start',type=float,default=.35)
    p.add_argument('--return-slow-end',type=float,default=.85)
    p.add_argument('--return-slow-scale',type=float,default=.5)
    p.add_argument('--return-slow-ramp-s',type=float,default=.4)
    p.add_argument('--place-slow-start',type=float,default=.25)
    p.add_argument('--place-slow-end',type=float,default=.65)
    p.add_argument('--place-slow-scale',type=float,default=.4)
    p.add_argument('--place-slow-ramp-s',type=float,default=1.)
    p.add_argument('--stack14-region',choices=('both','right-middle','left-middle'))
    p.add_argument('--device-root',default=REMOTE,help='Absolute shiki deployment root on the SDK device')
    p.add_argument('--host',default='hku_reconova@192.168.3.12')
    p.add_argument('--key',type=Path,default=Path.home()/'.ssh/s20_rental_ed25519')
    a=p.parse_args()
    os.environ['S20_PLANNER_BACKEND']=a.planner_backend
    if a.return_slow_stage:
        if a.execution!='native' or a.native_backend!='servoj_replay':
            raise ValueError('Local return slowdown requires native / servoj_replay')
        if not 0<=a.return_slow_start<a.return_slow_end<=1 or not 0<a.return_slow_scale<=1 or a.return_slow_ramp_s<=0:
            raise ValueError('Invalid local return window or scale')
    if a.place_slow_stage:
        if a.execution!='native' or a.native_backend!='servoj_replay':
            raise ValueError('Local stage slowdown requires native / servoj_replay')
        if not 0<=a.place_slow_start<a.place_slow_end<=1 or not 0<a.place_slow_scale<=1 or a.place_slow_ramp_s<=0:
            raise ValueError('Invalid local stage slowdown window or scale')
    REMOTE=a.device_root
    if not REMOTE.startswith('/'):raise ValueError('--device-root must be absolute')
    if a.stack14_region:os.environ['S20_STACK14_REGION']=a.stack14_region
    profile=load_profile();stack14=profile['task_mode']=='stacked14'
    validate_planner_execution(a,profile)
    if stack14 and a.execute:
        if a.execution!='native' or a.native_backend!='servoj_replay':
            raise ValueError('stacked14 requires --execution native --native-backend servoj_replay')
        if any(v is not None and not 0<v<=1 for v in (a.native_speed_scale,a.place_speed_scale,a.return_speed_scale)):
            raise ValueError('stacked14 speed scales must be in (0,1]')
    print('Planning mode: '+profile['task_mode']+'; handoff: '+profile['handoff_waypoint']+
          '; region: '+str(profile['packing']['worker_options'].get('stack14_region')),flush=True)
    print('Trajectory planner: '+a.planner_backend,flush=True)
    print('Package loading 实时监控：',flush=True)
    print('http://127.0.0.1:18765/',flush=True)
    cycle_command='run-native-cycle' if a.execution=='native' else 'run-cycle'
    if a.vacuum_feedback=='operator' and a.execution!='native':
        raise ValueError('Operator confirmation is implemented only for the native execution option')
    native_args=['--speed-scale',str(a.native_speed_scale),'--vacuum-feedback',a.vacuum_feedback] if a.execution=='native' else []
    if a.execution=='native' and a.native_backend!='native':
        native_args+=['--backend',a.native_backend]
    if a.execution=='native' and a.servo_head_taper_points:
        native_args+=['--servo-head-taper-points',str(a.servo_head_taper_points),
            '--servo-head-taper-scale',str(a.servo_head_taper_scale)]
    if a.rounds<1:raise ValueError('rounds must be positive')
    if a.execute and a.observation:raise ValueError('Real execution requires a fresh observation')
    if a.preview_rounds<1 or a.execute and a.preview_rounds!=1:
        raise ValueError('preview-rounds is positive and available only without execution')
    if a.preview_rounds>1 and not a.observation:
        raise ValueError('Repeated preview needs an explicitly recorded observation')
    a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ)
    env['PYTHONPATH']=os.pathsep.join(map(str,[ROOT/'experiments/s20_newton_update_20261020/runtime13',
        ROOT/'experiments/s20_greedy_async_20261023']))
    env.update(OMP_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1',WARP_CACHE_PATH=os.environ.get('WARP_CACHE_PATH',str(ROOT/'runs/warp_cache_shared')))
    ssh=['ssh','-i',str(a.key),'-o','BatchMode=yes','-o','ConnectTimeout=5',
        '-o','StrictHostKeyChecking=yes',a.host]
    scp=['scp','-q','-i',str(a.key),'-o','BatchMode=yes','-o','ConnectTimeout=5',
        '-o','StrictHostKeyChecking=yes']
    session_log=(a.output/'session.log').open('x')
    def run(command,**kwargs):
        kwargs.setdefault('stdout',session_log)
        kwargs.setdefault('stderr',subprocess.STDOUT)
        return subprocess.run(command,**kwargs)
    from live_progress import LiveProgress
    progress=LiveProgress(a.output,ROOT/'runs/s20_active_run.json',planner_backend=a.planner_backend,
        task_mode=profile['task_mode'],total_rounds=a.rounds if a.execute else a.preview_rounds,
        execute=a.execute,vacuum_feedback=a.vacuum_feedback,device_root=REMOTE)
    def say(message):
        print(message,flush=True)
        progress.message(message)
    def remote(*args):
        visible=a.vacuum_feedback=='operator' and 'run-native-cycle' in args
        run(ssh+[shlex.join(map(str,args))],check=True,
            **(dict(stdout=None,stderr=None) if visible else {}))
    def local(script,*args):
        run([sys.executable,str(HERE/script),*map(str,args)],env=env,check=True,cwd=ROOT)
    scene=a.scene_state.resolve() if a.scene_state else None
    report=dict(planner_backend=a.planner_backend,scope=__doc__,requested_rounds=a.rounds,execute=a.execute,rounds=[],
        trajectory_execution='existing_native_servoj_replay' if a.planner_backend=='moveit' and a.execute else None,
        deployment_profile=load_profile(),
        execution_backend=a.execution,
        perception_target=a.perception_target,
        contact_offset_z_m=a.contact_offset_z_m,
        vacuum_confirmation_source=a.vacuum_feedback,
        native_speed_scale=a.native_speed_scale if a.execution=='native' else None,
        place_speed_scale=a.place_speed_scale if a.execution=='native' else None,
        preview_rounds=a.preview_rounds,repeated_input_preview=a.preview_rounds>1,
        return_local_slowdown=dict(stage=a.return_slow_stage,start=a.return_slow_start,
            end=a.return_slow_end,scale=a.return_slow_scale,ramp_source_s=a.return_slow_ramp_s) if a.return_slow_stage else None,
        place_local_slowdown=dict(stage=a.place_slow_stage,start=a.place_slow_start,
            end=a.place_slow_end,scale=a.place_slow_scale,ramp_source_s=a.place_slow_ramp_s) if a.place_slow_stage else None,
        completed_hardware_cycles=0,completed_offline_previews=0,occupancy_source='planned_release_pose_assumption')
    workers=[]
    archives=[]
    observer=None
    planning_session=None
    camera_session=f'{REMOTE}/runs/{a.output.name}/camera_session'
    camera_started=False
    session_began=time.monotonic()
    try:
        if stack14 and a.execute:
            # A local git pull does not update the separately installed SDK tree.
            target=f'{REMOTE}/{REL}/native_cycle_bridge.py'
            check=run(ssh+[shlex.join(['sha256sum',target])],stdout=subprocess.PIPE,check=True,text=True)
            expected=hashlib.sha256((HERE/'native_cycle_bridge.py').read_bytes()).hexdigest()
            if check.stdout.split()[0]!=expected:
                raise RuntimeError('SDK bridge differs from local code at '+target+
                    '; sync deployment code or select --device-root before executing')
        if not a.observation:
            remote(f'{REMOTE}/{REL}/s20-device','camera-session','start','--folder',camera_session)
            camera_started=True
            observer=subprocess.Popen(ssh+[shlex.join([f'{REMOTE}/{REL}/s20-device','observe','--serve'])],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=session_log,text=True,bufsize=1)
            wait_for_observer_ready(observer)
        for index in range(a.rounds if a.execute else a.preview_rounds):
            out=a.output/f'round_{index+1}';out.mkdir()
            remote_out=f'{REMOTE}/runs/{a.output.name}/round_{index+1}'
            began=time.monotonic()
            if a.execute:
                say(f'[{index+1}/{a.rounds}] Returning to observation pose')
                remote('mkdir','-p',remote_out)
                remote(f'{REMOTE}/{REL}/s20-device','snapshot','--output',remote_out+'/before_observation.json')
                run(scp+[a.host+':'+remote_out+'/before_observation.json',str(out)],check=True)
                initial_state=json.loads((out/'before_observation.json').read_text())
                if a.vacuum_feedback=='digital' and initial_state['vacuum']['DI0']:
                    raise RuntimeError('Holding feedback is active (DI0=1); safely support and release '
                        'the previous box before an empty-arm restart. No return motion sent.')
                back=out/'observation_return'
                args=['--snapshot',out/'before_observation.json','--output',back,
                    '--vacuum-feedback',a.vacuum_feedback]
                if scene:args+=['--scene-state',scene]
                local('prepare_observation_return.py',*args)
                if json.loads((back/'cycle.json').read_text())['operations']:
                    remote_back=remote_out+'/observation_return'
                    run(scp+['-r',str(back),a.host+':'+remote_back],check=True)
                    return_error=None
                    try:
                        remote(f'{REMOTE}/{REL}/s20-device',cycle_command,'--cycle',remote_back+'/cycle.json',
                            '--action','/elfin_arm_controller/follow_joint_trajectory','--execute',
                            '--output',remote_out+'/observation_return_execution',*native_args)
                    except subprocess.CalledProcessError as exc:
                        return_error=exc
                    finally:
                        run(scp+['-r',a.host+':'+remote_out+'/observation_return_execution',str(out)],check=False)
                    feedback=out/'observation_return_execution/result.json'
                    if feedback.exists():
                        returned=json.loads(feedback.read_text())
                        if not returned['completed']:
                            raise RuntimeError('Observation return: '+returned.get('error','execution incomplete'))
                    elif return_error:
                        raise RuntimeError('Observation return failed; see session.log') from return_error
                row_return_s=time.monotonic()-began
            else:
                row_return_s=0.
            observation_began=time.monotonic()
            say(f'[{index+1}/{a.rounds}] '+('Loading recorded RGB-D/box fit (offline; no camera capture)' if a.observation else 'Acquiring current RGB-D and fitting box'))
            if a.observation:
                observation=a.observation.resolve()
            else:
                observe_args=[f'{REMOTE}/{REL}/s20-device','observe','--output',remote_out+'/observation',
                    '--camera-session',camera_session,'--perception-target',a.perception_target,
                    '--contact-offset-z-m',str(a.contact_offset_z_m)]
                if scene:
                    remote('mkdir','-p',remote_out)
                    run(scp+[str(scene),a.host+':'+remote_out+'/current_scene.json'],check=True)
                    observe_args+=['--scene-state',remote_out+'/current_scene.json']
                observe_error=None
                try:
                    observer.stdin.write(json.dumps(dict(argv=list(map(str,observe_args[2:]))))+'\n')
                    observer.stdin.flush()
                    response=json.loads(observer.stdout.readline())
                    if response['returncode']:raise RuntimeError(response.get('error','Observation failed'))
                except (RuntimeError,ValueError,OSError) as exc:
                    observe_error=exc
                if observe_error:
                    run(scp+['-r',a.host+':'+remote_out+'/observation',str(out)],check=False)
                else:
                    needed=['controller_snapshot.json','grasp.json','candidates.json','result.json',
                        'resolved_robot.urdf','observation/observation.json','observation/observed_box.json']
                    bundle=out/'observation_planning.tar'
                    with bundle.open('wb') as stream:
                        run(ssh+[shlex.join(['tar','-C',remote_out+'/observation','-cf','-',*needed])],
                            stdout=stream,check=True)
                    with tarfile.open(bundle) as saved:saved.extractall(out/'observation')
                    # Keep SCP from rewriting JSON while planning reads the small bundle.
                    archive=out/'observation_archive';archive.mkdir()
                    archives.append((subprocess.Popen(scp+['-r',a.host+':'+remote_out+'/observation',str(archive)],
                        stdout=session_log,stderr=subprocess.STDOUT),out))
                if observe_error:
                    details=out/'observation/observation/observation.json'
                    status=json.loads(details.read_text()).get('status') if details.exists() else None
                    raise RuntimeError('Perception: '+str(status or observe_error)+
                        '; recorded image and details in '+str(out/'observation')) from observe_error
                observation=out/'observation'
            row=dict(round=index+1,observation_s=time.monotonic()-observation_began,
                return_before_observation_s=row_return_s,hardware_cycle_completed=False)
            perception_result=observation/'result.json'
            if perception_result.exists():
                measured=json.loads(perception_result.read_text())
                row.update(observation_device_s=measured.get('wall_s'),
                    observation_device_timing_s=measured.get('timing_s'))
            report['rounds'].append(row)
            common=['--observation',str(observation/'observation/observation.json'),
                '--grasp',str(observation/'grasp.json'),'--site-urdf',str(HERE/'site_robot.urdf')]
            place=out/'place';pick=out/'pick';plan_began=time.monotonic()
            say(f'[{index+1}/{a.rounds}] '+('Preflighting complete stacked14 pick/flip/place/return' if stack14 else 'Preparing pick and asynchronous place paths'))
            if stack14:
                command=[sys.executable,str(HERE/'prepare_stack14_cycle.py'),*common,
                    '--snapshot',str(observation/'controller_snapshot.json'),'--output',str(out)]
                if scene:command+=['--scene-state',str(scene)]
                if planning_session is None:
                    from planning_session import PlanningSession
                    planning_session=PlanningSession(env,session_log,ROOT)
                planner=planning_session.submit(command[2:])
                workers.append(planner)
                preflight_code=planner.wait()
                row['preflight_wait_s']=time.monotonic()-plan_began
                if (out/'preflight.json').exists():
                    from preflight_timing import emit_summary
                    row['preflight_timing']=emit_summary(say,index,a.rounds,out,row['preflight_wait_s'])
                    progress.timing(index+1,row['preflight_timing'])
                if preflight_code:raise RuntimeError('Stack14 full-cycle preflight failed; see preflight.json/preflight.log')
            else:
                with (out/'place.log').open('x') as log:
                    command=[sys.executable,str(HERE/'prepare_observed_place.py'),*common,'--output',str(place)]
                    if scene:command+=['--scene-state',str(scene)]
                    planner=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,cwd=ROOT)
                workers.append(planner)
                with (out/'pick.log').open('x') as log:
                    run([sys.executable,str(HERE/'prepare_observed_pick.py'),*common,
                        '--snapshot',str(observation/'controller_snapshot.json'),'--output',str(pick)],
                        env=env,stdout=log,stderr=subprocess.STDOUT,check=True,cwd=ROOT)
            pick_result=json.loads((pick/'result.json').read_text())
            if not pick_result['success']:
                raise RuntimeError('Pick planning: '+pick_result.get('error','unknown failure'))
            pick_recipe=out/'pick_recipe'
            recipe_began=time.monotonic()
            local('compose_cycle.py','--pick',pick,'--output',pick_recipe)
            row['recipe_preparation_s']=time.monotonic()-recipe_began
            if planner.poll() is not None and (place/'result.json').exists():
                available=json.loads((place/'result.json').read_text())
                if not available['success']:
                    raise RuntimeError('Place planning: '+str(available.get('error','see place/result.json')))
            def dispatch(recipe,name,place_only=False):
                target=remote_out+'/'+recipe.name
                remote('mkdir','-p',remote_out)
                run(scp+['-r',str(recipe),a.host+':'+target],check=True)
                args=[f'{REMOTE}/{REL}/s20-device',cycle_command,'--cycle',target+'/cycle.json',
                    '--action','/elfin_arm_controller/follow_joint_trajectory','--execute',
                    '--output',remote_out+'/'+name]
                if place_only:
                    args+=['--place-only','--initial-holding']
                    if a.return_slow_stage:
                        args+=['--return-slow-stage',a.return_slow_stage,
                            '--return-slow-start',str(a.return_slow_start),'--return-slow-end',str(a.return_slow_end),
                            '--return-slow-scale',str(a.return_slow_scale),'--return-slow-ramp-s',str(a.return_slow_ramp_s)]
                    if a.place_slow_stage:
                        args+=['--place-slow-stage',a.place_slow_stage,
                            '--place-slow-start',str(a.place_slow_start),'--place-slow-end',str(a.place_slow_end),
                            '--place-slow-scale',str(a.place_slow_scale),'--place-slow-ramp-s',str(a.place_slow_ramp_s)]
                    if a.place_speed_scale is not None:
                        args+=['--place-speed-scale',str(a.place_speed_scale)]
                    if a.return_speed_scale is not None:
                        args+=['--return-speed-scale',str(a.return_speed_scale)]
                args+=native_args
                remote_error=None
                try:
                    remote(*args)
                except subprocess.CalledProcessError as exc:
                    remote_error=exc
                finally:
                    run(scp+['-r',a.host+':'+remote_out+'/'+name,str(out)],check=False)
                if not (out/name/'result.json').exists():
                    raise RuntimeError(f'{name}: remote execution failed; see session.log') from remote_error
                result=json.loads((out/name/'result.json').read_text())
                if not result['completed']:raise RuntimeError(result.get('error','Hardware sequence did not finish'))
            recipe=out/'cycle_recipe'
            if stack14:
                recipe_began=time.monotonic()
                local('compose_cycle.py','--pick',pick,'--place',place,'--output',recipe)
                row['recipe_preparation_s']+=time.monotonic()-recipe_began
                say(f"[{index+1}/{a.rounds}] 执行配方生成：{row['recipe_preparation_s']:.3f} 秒（预检之外）")
            if a.execute:
                say(f'[{index+1}/{a.rounds}] Executing contact, vacuum and '+profile['handoff_waypoint'])
                dispatch(pick_recipe,'pick_execution')
            arrived=time.monotonic();code=planner.wait()
            row['entry_wait_s']=time.monotonic()-arrived if a.execute else None
            if code:raise RuntimeError('Place subprocess failed; see place.log')
            result=json.loads((place/'result.json').read_text())
            row.update(place_compute_s=result['compute_s'],place_initialization_s=result['initialization_s'],
                planning_started_before_pick=True,actual_async_overlap_measured=a.execute and not stack14)
            if not result['success']:raise RuntimeError('Place planning: '+str(result.get('error','see place/result.json')))
            if not stack14:local('compose_cycle.py','--pick',pick,'--place',place,'--output',recipe)
            if a.execute:
                say(f'[{index+1}/{a.rounds}] Executing place, release and empty return')
                dispatch(recipe,'place_execution',place_only=True)
                scene=out/'place_execution/scene_state.json'
                row['hardware_cycle_completed']=True;report['completed_hardware_cycles']+=1
            else:
                scene=recipe/'next_scene_preview.json'
                report['completed_offline_previews']+=1
            row.update(wall_s=time.monotonic()-began,
                planning_and_pick_preparation_window_s=time.monotonic()-plan_began)
            (a.output/'result.json').write_text(json.dumps(report,indent=2))
            say(f'[{index+1}/{a.rounds}] '+('Hardware cycle completed' if a.execute else 'Offline preparation completed; no motion sent'))
    except BaseException as exc:
        report['error']=f'{type(exc).__name__}: {exc}'
        say('STOPPED: '+report['error'])
    finally:
        for worker in workers:
            if worker.poll() is None:worker.terminate();worker.wait()
        if planning_session is not None:
            planning_session.close()
        if observer is not None:
            if close_observer(observer):say('Perception worker exited with an error; see session.log')
        report['perception_archive_returncodes']=[]
        for archive,out in archives:
            code=archive.wait();report['perception_archive_returncodes'].append(code)
            if code==0:
                shutil.copytree(out/'observation_archive/observation',out/'observation',dirs_exist_ok=True)
                shutil.rmtree(out/'observation_archive')
        if any(report['perception_archive_returncodes']):
            say('Some perception media were not downloaded; remote originals retained. See session.log')
        if camera_started:
            try:remote(f'{REMOTE}/{REL}/s20-device','camera-session','stop','--folder',camera_session)
            except subprocess.CalledProcessError:
                say('Camera cleanup failed; see session.log (robot state unchanged)')
        report['session_wall_s']=time.monotonic()-session_began
        report['camera_session']=camera_session if camera_started else None
        (a.output/'result.json').write_text(json.dumps(report,indent=2))
        progress.finish(report)
        session_log.close()
    if a.execute:
        say(f'Completed hardware cycles: {report["completed_hardware_cycles"]}/{a.rounds}. Logs: {a.output}')
    else:
        say(f'Completed offline previews: {report["completed_offline_previews"]}/{a.preview_rounds}; no hardware motion. Logs: {a.output}')
    return 1 if 'error' in report else 0


if __name__=='__main__':raise SystemExit(main())
