"""Own one official camera driver for an online session; no robot commands."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def owned_driver_pid(folder):
    manifest=json.loads((folder/'driver.json').read_text())
    pid=manifest['pid']
    stat=(Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
    if stat[19]!=manifest['process_start_ticks'] or os.getpgid(pid)!=pid:
        raise RuntimeError('Camera session PID no longer belongs to this driver')
    return pid


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=('start','stop'))
    p.add_argument('--folder',type=Path,required=True)
    a=p.parse_args()
    if a.action=='start':
        from camera_receive import driver_configuration
        a.folder.mkdir(parents=True,exist_ok=False)
        params,command=driver_configuration()
        serial=params['serial_no'].lstrip('_')
        lock_dir=Path.home()/'.cache'/'s20-camera'
        lock_dir.mkdir(parents=True,exist_ok=True)
        with (lock_dir/serial).open('a') as lock, (a.folder/'driver.log').open('x') as log:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise SystemExit(f'D555 {serial} already belongs to a running S20 camera session')
            for proc in Path('/proc').glob('[0-9]*'):
                try:
                    if (proc/'exe').readlink().name!='realsense2_camera_node':
                        continue
                    args=(proc/'cmdline').read_bytes().split(b'\0')
                except (FileNotFoundError,PermissionError,ProcessLookupError):
                    continue
                if any(arg in args for arg in (f'serial_no:=_{serial}'.encode(),f'serial_no:={serial}'.encode())):
                    raise SystemExit(f'D555 {serial} already has a ROS driver (PID {proc.name})')
            env=dict(os.environ)
            env.setdefault('RMW_IMPLEMENTATION','rmw_cyclonedds_cpp')
            if env['RMW_IMPLEMENTATION']=='rmw_cyclonedds_cpp':
                env.setdefault('CYCLONEDDS_URI','<CycloneDDS><Domain><General><Interfaces>'
                               '<NetworkInterface name="eno1"/></Interfaces></General></Domain></CycloneDDS>')
            driver=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,
                                    env=env,pass_fds=(lock.fileno(),))
        stat=(Path('/proc')/str(driver.pid)/'stat').read_text().rsplit(')',1)[1].split()
        (a.folder/'driver.json').write_text(json.dumps(dict(pid=driver.pid,
            process_start_ticks=stat[19],command=command,parameters=params),indent=2))
        print(json.dumps(dict(camera_driver_pid=driver.pid,motion_sent=False)))
    else:
        try:
            pid=owned_driver_pid(a.folder)
            os.killpg(pid,signal.SIGINT)
            deadline=time.monotonic()+8
            while time.monotonic()<deadline:
                stat=(Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
                if stat[0]=='Z':break
                time.sleep(.1)
            else:
                if owned_driver_pid(a.folder)==pid:os.killpg(pid,signal.SIGTERM)
        except FileNotFoundError:
            pass


if __name__=='__main__':main()
