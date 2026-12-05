"""Optional offline MoveIt service; no controller/execute interface."""
import json
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R


def reserve_domain():
    # Locks keep separate offline sessions from sharing planning-scene services.
    import fcntl
    for domain in range(180,220):
        handle=open(f'/tmp/s20_moveit_domain_{domain}.lock','a+')
        try:fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:handle.close();continue
        return domain,handle
    raise RuntimeError('No free offline MoveIt ROS domain slot')


class MoveItBridge:
    instances=0
    def __init__(self,r):
        self.r=r;self.started=time.monotonic();self.calls=[]
        folder=Path(r.out)/'moveit';folder.mkdir(parents=True,exist_ok=True)
        self.log=(folder/'service.log').open('w')
        MoveItBridge.instances+=1
        self.domain,self.domain_lock=reserve_domain()
        env=dict(os.environ,ROS_DOMAIN_ID=str(self.domain),ROS_LOCALHOST_ONLY='1',PYTHONNOUSERSITE='1')
        env.pop('PYTHONPATH',None);env.pop('LD_LIBRARY_PATH',None)
        self.process=subprocess.Popen(['bash','-c',
            'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 "$1" "$2"',
            'moveit-offline',str(Path(__file__).with_name('moveit_service.py')),str(folder)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1,env=env)
        import atexit
        atexit.register(self.close)
        self.call(dict(op='configure',model=self.model()))
        actual=np.asarray(self.call(dict(op='fk',q=list(map(float,r.q))))['pose'])
        expected=r.state.body_q.numpy()[r.tcp]
        position_error=float(np.linalg.norm(actual[:3]-expected[:3]))
        rotation_error=float((R.from_quat(actual[3:]).inv()*R.from_quat(expected[3:])).magnitude())
        self.fk_parity=dict(position_error_m=position_error,rotation_error_rad=rotation_error)
        if position_error>.001 or rotation_error>np.radians(.1):raise RuntimeError('MoveIt/legacy FK calibration mismatch: '+str(self.fk_parity))
        self.initialization_s=time.monotonic()-self.started

    def close(self):
        if self.process.poll() is None:
            try:self.call(dict(op='stop'))
            except Exception:self.process.terminate()
            try:self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        self.log.close()
        if self.domain_lock is not None:self.domain_lock.close();self.domain_lock=None

    def call(self,message):
        import selectors
        if self.process.poll() is not None:raise RuntimeError('MoveIt service exited; see service.log')
        self.process.stdin.write(json.dumps(message)+'\n');self.process.stdin.flush()
        with selectors.DefaultSelector() as selector:
            selector.register(self.process.stdout,selectors.EVENT_READ)
            if not selector.select(90.):raise RuntimeError('MoveIt reply timeout; see service.log')
        line=self.process.stdout.readline()
        if not line:raise RuntimeError('MoveIt service closed its reply stream')
        reply=json.loads(line)
        if not reply.get('ok'):raise RuntimeError('MoveIt: '+reply.get('error','unknown failure'))
        return reply

    def model(self):
        r=self.r;c=r.collision;m=r.model
        path=getattr(r,'site_urdf',None) or r.planner_options['site_urdf']
        xml=ET.parse(path).getroot()
        for mesh in xml.iter('mesh'):
            name=mesh.get('filename')
            if name.startswith('/'):mesh.set('filename','file://'+name)
        for link in xml.findall('link'):
            for visual in link.findall('visual'):link.remove(visual)
        poses=r.state.body_q.numpy();base=poses[m.body_label.index('S20/elfin_base')]
        ET.SubElement(xml,'link',name='planning_world')
        joint=ET.SubElement(xml,'joint',name='planning_world_base',type='fixed')
        ET.SubElement(joint,'parent',link='planning_world');ET.SubElement(joint,'child',link='elfin_base')
        ET.SubElement(joint,'origin',xyz=' '.join(map(str,base[:3])),rpy=' '.join(map(str,R.from_quat(base[3:]).as_euler('xyz'))))
        srdf=ET.Element('robot',name=xml.get('name'));group=ET.SubElement(srdf,'group',name='arm')
        ET.SubElement(group,'chain',base_link='elfin_base',tip_link='suction_contact_frame')
        links=lambda i:m.body_label[int(c.bodies[i])].removeprefix('S20/')
        disabled=set()
        for i in c.arm:
            for j in c.arm:
                bi,bj=int(c.bodies[i]),int(c.bodies[j])
                if i<j and (c.rigid[bi]==c.rigid[bj] or (i,j) in c.filters):
                    a,b=sorted((links(i),links(j)))
                    if a!=b:disabled.add((a,b))
        for a,b in sorted(disabled):ET.SubElement(srdf,'disable_collisions',link1=a,link2=b,reason='Original model filter')
        definitions={}
        for i in c.objs:
            if i in c.arm:continue
            source=m.shape_source[i]
            if source is not None and hasattr(source,'_vertices'):
                shape=dict(kind='mesh',vertices=(np.asarray(source._vertices)*c.scales[i]).tolist(),faces=np.asarray(source._indices).reshape(-1,3).tolist())
            else:
                import newton
                if int(m.shape_type.numpy()[i])!=int(newton.GeoType.BOX):raise ValueError('Unsupported MoveIt scene primitive '+m.shape_label[i])
                shape=dict(kind='box',dimensions=(2*c.scales[i]).tolist())
            definitions[str(i)]=dict(shape,id=m.shape_label[i])
        policy=getattr(r,'planner_options',{}).get('joint_policy',dict(margin_deg=15,speed_deg_s=25,acceleration_deg_s2=50))
        limits={}
        for j in xml.findall('joint'):
            if j.get('type') not in ('revolute','continuous'):continue
            limit=j.find('limit')
            if limit is not None and j.get('name','').startswith('elfin_joint'):
                lo=float(limit.get('lower'))+np.radians(policy['margin_deg']);hi=float(limit.get('upper'))-np.radians(policy['margin_deg'])
                limit.set('lower',str(lo));limit.set('upper',str(hi));limit.set('velocity',str(np.radians(policy['speed_deg_s'])))
                limits[j.get('name')]=dict(has_velocity_limits=True,max_velocity=float(np.radians(policy['speed_deg_s'])),has_acceleration_limits=True,max_acceleration=float(np.radians(policy['acceleration_deg_s2'])))
        return dict(urdf=ET.tostring(xml,encoding='unicode'),srdf=ET.tostring(srdf,encoding='unicode'),definitions=definitions,
                    limits=limits,touch_links=sorted({links(i) for i in c.suction}),base_links=sorted({links(i) for i in c.base}))

    def plan(self,qstart,position,quaternion,name,joint_goal=None):
        r=self.r;c=r.collision;m=r.model;poses=r.state.body_q.numpy()
        active={c._body_id(v) for v in c.arrived}
        if c.current_source is not None:active.add(c._body_id(c.current_source))
        world=[];attached=None
        for i in c.objs:
            if i in c.arm:continue
            body=int(c.bodies[i])
            if body in r.boxes and body not in active and body!=r.w.held:continue
            local=c.local[i];rot=R.from_quat(local[3:]);pos=local[:3]
            if body>=0:
                br=R.from_quat(poses[body,3:]);pos=br.apply(pos)+poses[body,:3];rot=br*rot
            item=dict(index=str(i),pose=np.r_[pos,rot.as_quat()].tolist())
            if body==r.w.held:
                item['pose']=np.r_[r.w.grip_offset,r.w.grip_rot.as_quat()].tolist();attached=item
            else:world.append(item)
        source=c._body_id(c.current_source)
        source_id=next((m.shape_label[i] for i in c.objs if c.bodies[i]==source),None)
        initial_support=None
        if name=='PICK_VERTICAL_CLEARANCE' and source_id and r.w.held==source:
            depth=getattr(c,'source_ground_reference_depth_m',None)
            if depth is None or not np.isfinite(depth) or depth<0:
                raise RuntimeError('Initial lift lacks measured source-ground depth bound')
            if not c.validate(qstart,poses=poses):
                raise RuntimeError('Initial lift fails original native CAD start check: '+str(c.last_hits))
            initial_support=dict(native_start_validated=True,measured_reference_depth_m=float(depth))
        straight=joint_goal is None and '_FLIP' not in name
        began=time.monotonic()
        try:
            result=self.call(dict(op='plan',stage=name,q=list(map(float,qstart)),position=list(map(float,position)),quaternion=list(map(float,quaternion)),
                joint_goal=None if joint_goal is None else list(map(float,joint_goal)),straight=straight,world=world,attached=attached,source_id=source_id,
                initial_support=initial_support))
        except RuntimeError as exc:
            self.calls.append(dict(stage=name,wall_s=time.monotonic()-began,ok=False,error=str(exc)))
            raise
        self.calls.append(dict(stage=name,wall_s=time.monotonic()-began,planner=result['planner'],planning_s=result['planning_s']))
        if initial_support is not None:self.calls[-1]['initial_support']=initial_support
        rows=np.asarray(result['q']);times=np.asarray(result.get('times',[]))
        if len(times)==len(rows) and times[-1]>0 and np.all(np.diff(times)>0):
            grid=np.linspace(0,times[-1],max(2,int(np.ceil(times[-1]/.02))+1))
            rows=np.column_stack([np.interp(grid,times,rows[:,j]) for j in range(6)])
            result['duration_s']=float(times[-1])
        return rows,result
