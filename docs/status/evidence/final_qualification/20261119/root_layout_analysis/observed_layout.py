"""Offline sampled physical layout; never a planner input or acceptance judge."""
import argparse,gzip,hashlib,itertools,io,json,re,sys,tarfile,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from shapely.geometry import MultiPoint,Polygon
from shapely.ops import unary_union


def proto_fields(text):
    tokens=re.findall(r'"(?:\\.|[^"\\])*"|[-+\w.]+|[{}:]',text);i=0
    def message():
        nonlocal i
        result={}
        while i<len(tokens) and tokens[i]!='}':
            name=tokens[i];i+=1
            if tokens[i]=='{':
                i+=1;value=message();assert tokens[i]=='}';i+=1
            else:
                assert tokens[i]==':';i+=1;raw=tokens[i];i+=1
                value=json.loads(raw) if raw.startswith('"') else float(raw)
            result.setdefault(name,[]).append(value)
        return result
    result=message();assert i==len(tokens);return result


def one(record,key,default=None):return record.get(key,[default])[0]

def pose_matrix(row):
    pos=one(row,'position',{});q=one(row,'orientation',{})
    matrix=np.eye(4);matrix[:3,3]=[one(pos,k,0.) for k in 'xyz']
    matrix[:3,:3]=Rotation.from_quat([one(q,k,0.) for k in 'xyzw']).as_matrix()
    return matrix


def sdf_pose(element):
    matrix=np.eye(4)
    if element is not None:
        if element.attrib.get('relative_to'):raise ValueError('unsupported relative_to')
        values=list(map(float,element.text.split()));assert len(values)==6
        matrix[:3,3]=values[:3];matrix[:3,:3]=Rotation.from_euler('xyz',values[3:]).as_matrix()
    return matrix


def collision_points(sdf,run,mesh_inputs):
    points=[];model=ET.fromstring(sdf).find('model')
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            size=collision.find('geometry/box/size')
            if size is not None:
                dimensions=np.array(list(map(float,size.text.split())))
                corners=np.array([np.array(sign)*dimensions/2 for sign in itertools.product([-1,1],repeat=3)])
            else:
                mesh=collision.find('geometry/mesh')
                if mesh is None:raise ValueError('unsupported collision geometry')
                uri=mesh.findtext('uri')
                if not uri.startswith('model://'):raise ValueError('unsupported mesh resource URI:'+uri)
                relative=Path(uri[len('model://'):])
                if relative.is_absolute() or '..' in relative.parts:raise ValueError('unsafe mesh resource')
                member=str(Path('src/luggage_gazebo/models')/relative)
                with tarfile.open(run/'runtime_sources.tar.gz') as archive:
                    raw=archive.extractfile(member).read()
                receipt=json.loads((run/'build_receipt.json').read_text())
                digest=hashlib.sha256(raw).hexdigest()
                if digest!=receipt['source_after'][member]:raise ValueError('collision mesh differs from frozen receipt')
                import trimesh
                geometry=trimesh.load(io.BytesIO(raw),file_type=relative.suffix[1:],process=False)
                corners=np.asarray(geometry.vertices,dtype=float)
                scale=np.array(list(map(float,mesh.findtext('scale','1 1 1').split())))
                if len(scale)!=3 or not np.isfinite(corners).all():raise ValueError('invalid mesh coordinates')
                corners=corners*scale
                mesh_inputs.append(dict(uri=uri,archive_member=member,sha256=digest,scale=scale.tolist(),vertex_count=len(corners)))
            transform=sdf_pose(link.find('pose'))@sdf_pose(collision.find('pose'))
            points.extend(corners@transform[:3,:3].T+transform[:3,3])
    assert points;return np.asarray(points)


def analyze(run,archive,output,completed_count=None):
    sys.path.insert(0,'scripts/production')
    from packing_diagnosis.evidence import driver_message,unpack_source
    bindings=unpack_source(run,archive,Path.cwd())
    assert all(row['receipt_sha256'] in (None,row['archive_sha256']) for row in bindings)
    from luggage_description.scene_tf_config_utils import load_scene_tf_config,world_transform
    from luggage_description.scene_mesh_utils import container_model_name
    from luggage_description.container_geometry import normalize_descriptor,floor_area,EPS
    launch=json.loads((run/'runtime/launch.json').read_text());driver=json.loads((run/'driver/manifest.json').read_text())
    scene_path=archive/'src/luggage_description/config'/Path(launch['resolved']['scene_tf_config']).name
    scene=load_scene_tf_config(scene_path);xyz,rpy=world_transform(scene,'container_link')
    world_container=np.eye(4);world_container[:3,3]=xyz;world_container[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
    container_world=np.linalg.inv(world_container)
    summary=json.loads((run/'reference/summary.json').read_text())
    completed_units=driver['completed_boxes']
    if completed_count is not None:
        if not 1<=completed_count<=len(completed_units):raise ValueError('completed_count exceeds actual completions')
        completed_units=completed_units[:completed_count]
    def selected_sample(row):
        if row.get('exit_code')!=0 or not row.get('bytes'):return False
        if completed_count is None:return True
        return '_'+completed_units[-1]['plan_digest'][:16]+':COMPLETE:' in row['phase']
    sample=next(row for row in reversed(summary['pose_samples']) if selected_sample(row))
    raw=gzip.decompress((run/'reference'/sample['file']).read_bytes())
    assert len(raw)==sample['bytes'] and hashlib.sha256(raw).hexdigest()==sample['sha256']
    models={}
    for row in proto_fields(raw.decode())['pose']:
        name=one(row,'name')
        # Pose_V also repeats child-link names; only root model identities
        # participate in this world-frame analysis.
        if not (name==container_model_name(scene) or name.startswith('pickup_box_')):continue
        if name in models:raise ValueError('ambiguous pose model name:'+name)
        models[name]=row
    native_container=pose_matrix(models[container_model_name(scene)])
    residual=float(abs(native_container-world_container).max())
    if residual>EPS:raise ValueError('physical container datum does not match frozen active TF:'+str(residual))
    releases={};spawns=[];responses={};inputs=[];mesh_inputs=[]
    for record in driver['records']:
        filename=record['file']
        if not any(name in filename for name in ['physics_release_report','physics_spawn_response','prepare_response']):continue
        msg=driver_message(run,record);inputs.append(dict(file='driver/'+filename,sha256=record['sha256']))
        if 'physics_release_report' in filename:
            report=json.loads(msg.data)
            if report['success']:
                assert hashlib.sha256(report['dynamic_sdf'].encode()).hexdigest()==report['sdf_sha256']
                releases[report['model']]=report
        elif 'physics_spawn_response' in filename:
            if msg.success:spawns.append(msg.box.id)
        elif msg.success:responses[msg.plan.plan_digest]=msg
    boxes=[];floor_polygons=[]
    candidates=list((run/'runtime/map_owner').glob('*/geometry.yaml'));assert len(candidates)==1
    import yaml
    export=yaml.safe_load(candidates[0].read_text())
    assert export['schema']=='uld_geometry_export_v1'
    assert hashlib.sha256(export['descriptor_json'].encode()).hexdigest()==export['descriptor_sha256']
    hull=normalize_descriptor(json.loads(export['descriptor_json']))
    for completed in completed_units:
        name=spawns[completed['index']-1];report=releases[name];actual_model=pose_matrix(models[name])
        points=collision_points(report['dynamic_sdf'],run,mesh_inputs);transform=container_world@actual_model
        actual=points@transform[:3,:3].T+transform[:3,3]
        if not np.isfinite(actual).all():raise ValueError('nonfinite physical collision pose')
        footprint=MultiPoint(actual[:,:2]).convex_hull
        response=responses[completed['plan_digest']]
        trace=json.loads(response.trace_json)
        admission=next(r[2] for r in trace if r[0]=='bound_placement_admission' and r[1]==response.plan.candidate_id and r[2]['accepted'])
        support=admission['bottom_z_floor_relative_container_m']
        if abs(support)<=EPS:floor_polygons.append(footprint)
        boxes.append(dict(index=completed['index'],model=name,plan_digest=completed['plan_digest'],
            actual_model_container_xyz=transform[:3,3].tolist(),actual_collision_min_container=actual.min(axis=0).tolist(),
            actual_collision_max_container=actual.max(axis=0).tolist(),physical_footprint_xy_container=list(footprint.exterior.coords),
            native_planned_support_z_floor_relative_m=support,native_support_ratio=admission['support_ratio'],
            observed_bottom_minus_floor_m=float(actual[:,2].min()-hull.floor_z),
            sdf_sha256=report['sdf_sha256']))
    from luggage_description.container_geometry import y_max_at_z
    floor=Polygon([(-hull.half_x,-hull.half_y),(hull.half_x,-hull.half_y),
        (hull.half_x,y_max_at_z(hull,hull.floor_z)),(-hull.half_x,y_max_at_z(hull,hull.floor_z))])
    area=unary_union(floor_polygons).intersection(floor).area
    gaps=[dict(boxes=[i['index'],j['index']],projected_horizontal_gap_m=Polygon(i['physical_footprint_xy_container']).distance(Polygon(j['physical_footprint_xy_container'])))
        for i,j in itertools.combinations(boxes,2) if abs(i['native_planned_support_z_floor_relative_m'])<=EPS and abs(j['native_planned_support_z_floor_relative_m'])<=EPS]
    result=dict(schema='sampled-physical-layout-v1',run=str(run),reference_sample=sample,
        completed_count=len(completed_units),milestone_sample=completed_count is not None,
        first_planned_stack=next((row['index'] for row in boxes if row['native_planned_support_z_floor_relative_m']>EPS),None),
        floor_polygon_xy_container=list(floor.exterior.coords),
        excluded_uncompleted_models=sorted(set(releases)-{row['model'] for row in boxes}),
        source_archive_sha256=hashlib.sha256((run/'runtime_sources.tar.gz').read_bytes()).hexdigest(),
        active_scene_sha256=hashlib.sha256(scene_path.read_bytes()).hexdigest(),
        analysis_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        frame='container absolute; transform from frozen active scene, independently checked against actual Gazebo container model',
        container_transform_max_error=residual,boxes=boxes,floor_area_m2=floor_area(hull),
        observed_footprint_area_of_native_floor_units_m2=area,
        observed_footprint_fraction_of_native_floor_units=area/floor_area(hull),floor_pair_gaps=gaps,
        inputs=inputs,mesh_inputs=mesh_inputs,limitations=['Single sampled physical model state, not statistical stability or full-run motion clearance',
        'Floor-unit membership is the recorded O planned-support layer; actual bottom-plane offsets reported separately',
        'Declared collision-geometry XY convex projection is a footprint, not physical contact patch or support ratio',
        'No GT pose/dimension is supplied to planning; no predicted target substitutes for observed occupancy'])
    with output.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--archive-dir',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--completed-count',type=int)
    args=p.parse_args();analyze(args.run,args.archive_dir,args.output,args.completed_count)
