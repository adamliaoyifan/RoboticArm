"""Run one preserved native world and record actual renderer library identity."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import psutil


def residuals():
    result=subprocess.run(['pgrep','-af',r'(^|/)(ign gazebo|gz sim)|ros2 launch luggage_gazebo|ros_gz_bridge|parameter_bridge'],capture_output=True,text=True)
    if result.returncode not in (0,1):
        raise RuntimeError(result.stderr)
    return result.stdout.splitlines()


def mapped_libraries(pid):
    records={}
    for process in [psutil.Process(pid),*psutil.Process(pid).children(recursive=True)]:
        try:
            maps=Path('/proc')/str(process.pid)/'maps'
            for line in maps.read_text().splitlines():
                path=line.split()[-1]
                if path.startswith('/') and ('rendering6' in path or 'libOgre' in path or 'sensors6-gpu_lidar' in path):
                    file=Path(path)
                    records[path]=dict(sha256=hashlib.sha256(file.read_bytes()).hexdigest(),pid=process.pid)
        except (ProcessLookupError,psutil.NoSuchProcess):
            continue
    return records


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--stop-script',type=Path,required=True)
    parser.add_argument('--plugin-path',type=Path)
    parser.add_argument('--library-path',type=Path)
    parser.add_argument('--expected-renderer-sha',required=True)
    parser.add_argument('--expected-sensor-sha',required=True)
    args=parser.parse_args()
    args.out.mkdir(exist_ok=False,parents=True)
    world=args.out/'world.sdf';world.write_bytes(args.world.read_bytes())
    record=dict(scored_units=0,world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                residuals_before=residuals())
    if record['residuals_before']:
        (args.out/'manifest.json').write_text(json.dumps(record,indent=2)+'\n')
        raise RuntimeError('Simulation slot occupied')
    env=dict(os.environ,IGN_PARTITION='rendering-last-ray-'+args.out.name,ROS_DOMAIN_ID='7')
    if args.plugin_path:
        if not args.plugin_path.is_dir():
            raise ValueError('Renderer plugin directory missing')
        env['IGN_RENDERING_PLUGIN_PATH']=str(args.plugin_path.resolve())
    if args.library_path:
        env['LD_LIBRARY_PATH']=str(args.library_path.resolve())+os.pathsep+env.get('LD_LIBRARY_PATH','')
    record['renderer_environment']={k:v for k,v in env.items() if k in ('IGN_RENDERING_PLUGIN_PATH','LD_LIBRARY_PATH','DISPLAY','IGN_PARTITION','ROS_DOMAIN_ID')}
    command=['ign','gazebo','-s','-r','--render-engine-server','ogre',str(world.resolve())]
    record['command']=command
    start=time.monotonic()
    with (args.out/'launch.log').open('wb') as log:
        process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        record['pid']=process.pid
        Path('/tmp/elfin_humble_sim.pid').write_text(str(process.pid)+'\n')
        try:
            command=['ign','topic','-e','-n','3','--json-output','-t','/capacity_plane_probe/points']
            record['capture_command']=command
            with (args.out/'cloud.json').open('wb') as out,(args.out/'capture.stderr').open('wb') as err:
                capture=subprocess.run(command,stdout=out,stderr=err,env=env,timeout=90)
            record['capture_exit']=capture.returncode
            record['mapped_libraries']=mapped_libraries(process.pid)
            renderers=[v for p,v in record['mapped_libraries'].items() if 'rendering6-ogre' in p]
            record['renderer_identity_captured']=(len(renderers)==1 and renderers[0]['sha256']==args.expected_renderer_sha)
            record['expected_renderer_sha256']=args.expected_renderer_sha
            sensors=[v for p,v in record['mapped_libraries'].items() if 'sensors6-gpu_lidar' in p]
            record['sensor_identity_captured']=(len(sensors)==1 and sensors[0]['sha256']==args.expected_sensor_sha)
        except subprocess.TimeoutExpired:
            record['capture_timeout']=True
        finally:
            record['capture_elapsed_s']=time.monotonic()-start
            with (args.out/'teardown.log').open('wb') as log:
                result=subprocess.run([str(args.stop_script),'--owned-pgid',str(process.pid)],stdout=log,stderr=subprocess.STDOUT,timeout=40)
            record['teardown_exit']=result.returncode
            process.wait(timeout=10)
            record['launch_exit']=process.returncode
            pidfile=Path('/tmp/elfin_humble_sim.pid')
            if pidfile.exists() and pidfile.read_text().strip()==str(process.pid):
                pidfile.unlink()
            record['residuals_after']=residuals()
            raw=(args.out/'cloud.json').read_bytes()
            (args.out/'cloud_stream.json').write_bytes(raw)
            text=raw.decode(); decoder=json.JSONDecoder(); clouds=[]
            while text.strip():
                parsed, end=decoder.raw_decode(text.lstrip()); clouds.append(parsed)
                text=text.lstrip()[end:]
            record['captured_frames']=len(clouds)
            assert len(clouds)==3
            record['frame_files']=[]
            for i, cloud in enumerate(clouds):
                name='cloud.json' if i==0 else f'cloud{i+1:02d}.json'
                path=args.out/name; path.write_text(json.dumps(cloud))
                record['frame_files'].append(dict(path=name,sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
            raw=(args.out/'cloud.json').read_bytes()
            record['cloud_sha256']=hashlib.sha256(raw).hexdigest()
            record['cloud_bytes']=len(raw)
            (args.out/'manifest.json').write_text(json.dumps(record,indent=2)+'\n')
    if record.get('capture_exit')!=0 or not record.get('renderer_identity_captured') or not record.get('sensor_identity_captured') or record['residuals_after']:
        raise RuntimeError('Native capture or renderer identity incomplete')
    print(json.dumps(record))


if __name__=='__main__':
    main()
