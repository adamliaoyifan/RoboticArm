"""Offline CDR provenance join. No nodes, clients, solvers, or replay calls."""
import gzip
import hashlib
import inspect
import json
import time
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from moveit_msgs.msg import PlanningScene, PlanningSceneWorld, AttachedCollisionObject
from luggage_msgs.srv import RefineSnapshotToolTargetV2
from uld_occ_observer.srv import ReadCells, GetSnapshot
from luggage_mapping.observer import ObserverConfiguration
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.container_structure import _intersects
from luggage_planning.placement_prior.volume import _rectangles
from luggage_planning.placement_prior.contracts import Transform

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
OUT = Path(__file__).resolve().parent
NATIVE = ROOT / 'docs/status/evidence/g12_atlas_native_timing/20261124'
REVIEW = ROOT / 'docs/status/evidence/g12_atlas_review_audit/20261125'
CAPTURE = ROOT / 'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1'
receipts = {}


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path):
    data = path.read_bytes()
    receipts[str(path)] = dict(bytes=len(data), sha256=sha(data))
    return data


def json_read(path):
    return json.loads(read(path))


def decode(path, row, kind):
    stored = read(path)
    assert sha(stored) == row['stored_sha256']
    raw = gzip.decompress(stored)
    assert sha(raw) == row['sha256']
    return deserialize_message(raw, kind)


def plane_id(request_id):
    branch, rest = request_id.split(':aperture:', 1)
    return branch + ':aperture:' + ':'.join(rest.split(':')[:2])


def pose(p):
    return Transform((p.position.x,p.position.y,p.position.z),
                     (p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w))


def canonical(obj):
    return json.dumps(message_to_ordereddict(obj),sort_keys=True).encode()


def hits(center, rotation, half, centers, halves):
    """Vectorized same 15 separating axes and 1e-12 tolerance as frozen SAT."""
    delta = center - centers
    axes = [*np.eye(3), *rotation.T]
    axes.extend(np.cross(np.eye(3)[i], rotation[:, j]) for i in range(3) for j in range(3))
    result = np.ones(len(centers), dtype=bool)
    for axis in axes:
        projected = np.abs(delta[:, 0]*axis[0]+delta[:, 1]*axis[1]+delta[:, 2]*axis[2])
        radius = np.sum(halves*np.abs(axis), axis=1) + half @ np.abs(rotation.T @ axis)
        result &= projected <= radius + 1e-12
    return result


def main():
    started = time.monotonic()
    # Analytic touching/separation plus seeded comparisons to frozen scalar SAT.
    zero = np.zeros(3)
    eye = np.eye(3)
    half = np.ones(3)
    assert hits(zero, eye, half, np.array([[2.,0,0],[3.,0,0]]), np.ones((2,3))).tolist() == [True, False]
    rng = np.random.default_rng(1942)
    for _ in range(5):
        rotation = Rotation.random(random_state=rng).as_matrix()
        centers = rng.uniform(-3, 3, (50, 3))
        halves = rng.uniform(.1, 1, (50, 3))
        assert hits(zero, rotation, half, centers, halves).tolist() == [
            _intersects(zero, rotation, half, c, h) for c, h in zip(centers, halves)]
    for obj in (ObserverConfiguration, _rectangles, _intersects, Transform):
        read(Path(inspect.getfile(obj)))
    read(Path(__file__))
    # Prior diagnostic demonstrates reserialized bytes vary without changed fields.
    serialization_diagnostic={}
    for label,kind in [('attached',AttachedCollisionObject),('world',PlanningSceneWorld)]:
        copies=[read(OUT/(label+str(i)+'.cdr')) for i in range(5)]
        canonical_hashes=[sha(canonical(deserialize_message(raw,kind))) for raw in copies]
        assert len(set(canonical_hashes))==1
        serialization_diagnostic[label]=dict(distinct_serialized_hashes=len(set(map(sha,copies))),
            distinct_canonical_field_hashes=len(set(canonical_hashes)))

    launch = json_read(CAPTURE/'runtime/launch.json')
    config_paths = [Path(launch['map_owner'][key]) for key in ('geometry_file','config_file')]
    for path in config_paths:
        read(path)
    config = ObserverConfiguration.load(*config_paths)
    scene_path = Path(launch['resolved']['scene_tf_config'])
    read(scene_path)
    xyz, rpy = world_transform(load_scene_tf_config(scene_path), 'container_link')
    world_rotation = Rotation.from_euler('xyz', rpy).as_matrix()
    world_translation = np.array(xyz)
    policy = launch['collision_policy']
    margin = np.array([policy['collision_margin_m']]*2+[policy['vertical_collision_margin_m']])
    nx, ny, nz = config.dimensions_xyz
    descriptor = config.descriptor()
    origin = np.array([-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z']])
    resolution = config.resolution_m
    boundary_rows = [json.loads(line) for line in read(CAPTURE/'runtime/prepare/boundaries.jsonl').splitlines()]
    lease_row = next(r for r in boundary_rows if r['boundary']=='observer_get_snapshot_response')
    lease = decode(CAPTURE/'runtime/prepare'/lease_row['file'], lease_row, GetSnapshot.Response)
    identity = message_to_ordereddict(lease.identity)
    assert identity['config_digest'] == config.config_digest
    assert identity['geometry_hash'] == descriptor['geometry_hash']
    states, evidence = bytearray(), bytearray()
    pages = []
    pending = None
    for row in boundary_rows:
        if row['boundary'] == 'observer_read_cells_request':
            pending = decode(CAPTURE/'runtime/prepare'/row['file'], row, ReadCells.Request)
            assert pending.handle == lease.handle and list(pending.begin)==[0,0,0]
            assert list(pending.end)==[nx,ny,nz] and pending.cursor==len(states)
        elif row['boundary'] == 'observer_read_cells_response':
            response = decode(CAPTURE/'runtime/prepare'/row['file'], row, ReadCells.Response)
            assert pending is not None and message_to_ordereddict(response.identity)==identity
            assert response.validity.generation==lease.validity.generation
            assert len(response.states)==len(response.evidence_sources)
            states.extend(response.states)
            evidence.extend(response.evidence_sources)
            assert response.next_cursor==len(states)
            pages.append(dict(file=row['file'], cursor=pending.cursor, next_cursor=response.next_cursor,
                              done=response.done, status=response.status))
            pending = None
    assert len(states)==nx*ny*nz and pages[-1]['done']
    state = np.frombuffer(states, dtype=np.uint8)
    source = np.frombuffer(evidence, dtype=np.uint8)
    assert all((s,e) in {(0,0),(1,1),(1,2),(1,4),(2,1),(2,3),(3,0)} for s,e in zip(states,evidence))
    # Reconstruct deterministic frozen coalescing order, retaining constituent cell IDs.
    by_height = {}
    grid = state.reshape(nz,ny,nx)
    for y in range(ny):
        for x in range(nx):
            start = None
            for z in range(nz+1):
                blocked = z<nz and grid[z,y,x] in (0,2)
                if blocked and start is None:
                    start=z
                if not blocked and start is not None:
                    by_height.setdefault((start,z),{}).setdefault(y,[]).append(x)
                    start=None
    runs=[]
    for (start,stop), rows in sorted(by_height.items()):
        bottom=origin[2]+start*resolution
        top=min(origin[2]+stop*resolution,descriptor['ceiling_z'])
        for x0,x1,y0,y1 in _rectangles(rows):
            center=np.array([origin[0]+(x0+x1)*.5*resolution,origin[1]+(y0+y1)*.5*resolution,(bottom+top)/2])
            dims=np.array([(x1-x0)*resolution,(y1-y0)*resolution,top-bottom])
            zz,yy,xx=np.meshgrid(np.arange(start,stop),np.arange(y0,y1),np.arange(x0,x1),indexing='ij')
            cells=(xx+nx*(yy+ny*zz)).ravel()
            runs.append((center,dims,cells))
    overlaps=json_read(NATIVE/'plane_payload01.json')
    bindings=json_read(REVIEW/'bindings.json')
    bound={row['plane_id']:row for row in bindings['details']}
    native_rows=[json.loads(line) for line in read(NATIVE/'native_call_index.jsonl').splitlines()]
    records={row['file']:row for row in json_read(NATIVE/'carry_native01/summary.json')['records']}
    representatives={}
    for row in native_rows:
        if row['mode']=='online':
            representatives.setdefault(plane_id(row['wire_request_id']),row)
    contexts={}
    attached_objects={}
    plane_rows=[]
    witness_arrays={}
    per_category_planes=Counter()
    per_category_cells=Counter()
    all_cells=set()
    for plane_index, overlap in enumerate(overlaps['rows']):
        key=overlap['plane_id']
        row=representatives[key]
        req=decode(NATIVE/'carry_native01'/row['request_file'],records[row['request_file']],RefineSnapshotToolTargetV2.Request)
        assert req.request_id==row['wire_request_id'] and req.scene_sha256==sha(bytes(req.scene_cdr))
        binding=bound[key]
        assert req.scene_sha256==binding['scene_sha256']
        if req.scene_sha256 not in contexts:
            scene=deserialize_message(bytes(req.scene_cdr),PlanningScene)
            attached=scene.robot_state.attached_collision_objects
            assert len(attached)==1
            assert attached[0].link_name==attached[0].object.header.frame_id=='suction_contact_frame'
            attached_objects[req.scene_sha256]=attached[0].object
            boxes={obj.id:obj for obj in scene.world.collision_objects if obj.id.startswith('placement-prior-occ-voxel-')}
            assert set(boxes)=={'placement-prior-occ-voxel-'+str(i) for i in range(len(runs))}
            max_error=0.
            for i,(center,dims,cells) in enumerate(runs):
                obj=boxes['placement-prior-occ-voxel-'+str(i)]
                assert obj.header.frame_id=='world' and len(obj.primitives)==len(obj.primitive_poses)==1
                assert obj.primitives[0].type==1
                p=obj.primitive_poses[0]
                actual=np.array([p.position.x,p.position.y,p.position.z])
                rot=Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix()
                # Generated objects have a zero/default object pose; primitive pose is absolute.
                assert [obj.pose.position.x,obj.pose.position.y,obj.pose.position.z]==[0.,0.,0.]
                assert [obj.pose.orientation.x,obj.pose.orientation.y,obj.pose.orientation.z,obj.pose.orientation.w] in ([0.,0.,0.,0.],[0.,0.,0.,1.])
                error=max(np.max(np.abs(actual-(world_rotation@center+world_translation))),
                          np.max(np.abs(rot-world_rotation)),np.max(np.abs(np.array(obj.primitives[0].dimensions)-dims-2*margin)))
                max_error=max(max_error,float(error))
                assert error<1e-12
            contexts[req.scene_sha256]=dict(scene_sha256=req.scene_sha256,
                review_attached_serialized_sha256=binding['attached_sha256'],review_world_serialized_sha256=binding['world_sha256'],
                attached_sha256=sha(canonical(attached[0])),world_sha256=sha(canonical(scene.world)),
                child_hash_encoding='canonical ROS field JSON, sorted keys; full scene CDR is original SHA-verified source',
                snapshot_ids=[],matched_run_boxes=len(runs),maximum_geometry_error=max_error,
                map_identity=identity,validity_generation=lease.validity.generation,
                state_sha256=sha(states),evidence_sources_sha256=sha(evidence))
        context=contexts[req.scene_sha256]
        assert context['review_attached_serialized_sha256']==binding['attached_sha256']
        assert context['review_world_serialized_sha256']==binding['world_sha256']
        obj=attached_objects[req.scene_sha256]
        object_pose=pose(obj.pose)
        if object_pose.quaternion_xyzw==(0.,0.,0.,0.):
            assert object_pose.translation==(0.,0.,0.)
            object_pose=Transform((0.,0.,0.),(0.,0.,0.,1.))
        payload_pose=pose(req.world_from_tool).compose(object_pose).compose(pose(obj.primitive_poses[0]))
        assert np.max(np.abs(np.array(payload_pose.translation)-overlap['payload_center_world']))<1e-12
        assert np.max(np.abs(Rotation.from_quat(payload_pose.quaternion_xyzw).as_matrix()-overlap['payload_rotation_world']))<1e-12
        assert np.max(np.abs(np.array(obj.primitives[0].dimensions)-overlap['payload_dimensions']))<1e-12
        if req.snapshot_id not in context['snapshot_ids']:
            context['snapshot_ids'].append(req.snapshot_id)
        run_indices=[int(name.rsplit('-',1)[1]) for name in overlap['intersection_ids']]
        cells=np.unique(np.concatenate([runs[i][2] for i in run_indices])) if run_indices else np.array([],dtype=np.int64)
        x=cells%nx
        y=(cells//nx)%ny
        z=cells//(nx*ny)
        centers=origin+(np.stack([x,y,z],axis=1)+.5)*resolution
        halves=np.full((len(cells),3),resolution/2)
        tops=np.minimum(origin[2]+(z+1)*resolution,descriptor['ceiling_z'])
        bottoms=origin[2]+z*resolution
        centers[:,2]=(tops+bottoms)/2
        halves[:,2]=(tops-bottoms)/2
        center=world_rotation.T@(np.array(overlap['payload_center_world'])-world_translation)
        rotation=world_rotation.T@np.array(overlap['payload_rotation_world'])
        half=np.array(overlap['payload_dimensions'])/2
        selected=cells[hits(center,rotation,half,centers,halves+margin)]
        assert bool(len(selected))==bool(overlap['intersection_count'])==binding['per_request_overlap']
        categories=Counter()
        for s,e in zip(state[selected],source[selected]):
            category={(0,0):'unknown',(2,1):'sensor_occupied',(2,3):'structure'}[int(s),int(e)]
            categories[category]+=1
        for category,count in categories.items():
            per_category_planes[category]+=1
            per_category_cells[category]+=count
        all_cells.update(int(c) for c in selected)
        witness_key='plane_'+str(plane_index)
        witness_arrays[witness_key]=selected.astype(np.int32)
        plane_rows.append(dict(plane_id=key,request_file=row['request_file'],request_sha256=row['request_sha256'],
            scene_sha256=req.scene_sha256,attached_sha256=context['attached_sha256'],
            map_state_sha256=sha(states),map_evidence_sources_sha256=sha(evidence),
            run_overlap_count=len(run_indices),overlapping_inflated_native_cell_counts=dict(categories),
            cell_indices_array=witness_key))
    np.savez_compressed(OUT/'overlapping_cell_indices.npz',**witness_arrays)
    np.savez_compressed(OUT/'map_cells.npz',states=state,evidence_sources=source)
    unique_categories=Counter({})
    for c in all_cells:
        unique_categories[{(0,0):'unknown',(2,1):'sensor_occupied',(2,3):'structure'}[int(state[c]),int(source[c])]]+=1
    output=dict(scope='Exact archived native cell provenance under archived collision inflation; not physical occupancy, IK, arm, route, or exploration-success proof',
        product_revision='9281eb37c0e8f174335b98dd421f5f85bd30dbeb',native_calls=0,rpc_calls=0,
        planes=len(plane_rows),overlapping_planes=sum(bool(r['run_overlap_count']) for r in plane_rows),
        per_category_planes=dict(per_category_planes),per_category_cell_plane_pairs=dict(per_category_cells),
        unique_overlapping_cells_by_category=dict(unique_categories),
        unknown_only_planes=sum(set(r['overlapping_inflated_native_cell_counts'])=={'unknown'} for r in plane_rows),
        mixed_unknown_sensor_planes=sum(set(r['overlapping_inflated_native_cell_counts'])=={'unknown','sensor_occupied'} for r in plane_rows),
        original_map_state_source_counts={str(k):v for k,v in Counter(zip(states,evidence)).items()},
        grid=dict(dimensions_xyz=list(config.dimensions_xyz),origin_container=origin.tolist(),resolution_m=resolution,
                  cell_index='x + nx*(y + ny*z)',height_datum='container absolute'),
        collision_margin_xyz=margin.tolist(),world_from_container=dict(translation=xyz,rpy=rpy),
        source_join='Same capture lease identity/generation on all pages; regenerated ordered boxes equal every scene voxel ID/pose/size within 1e-12; per-plane scene SHA matches independent bindings, own attached geometry reproduces overlap input within 1e-12',
        serialization_diagnostic=serialization_diagnostic,
        synthetic_comparisons=252,pages=pages,scenes=list(contexts.values()),rows=plane_rows,
        elapsed_s=time.monotonic()-started)
    with (OUT/'results.json').open('x') as stream:
        json.dump(output,stream,indent=2)
    with (OUT/'input_receipts.json').open('x') as stream:
        json.dump(receipts,stream,indent=2)
    print(json.dumps({k:v for k,v in output.items() if k not in ('rows','scenes','pages')},indent=2))


if __name__=='__main__':
    main()
