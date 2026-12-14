"""Recover pre-release, accepted-top and next-prepare maps from execution RPCs.

No interpolation of map revisions or timestamps. Pre-release means the last
complete captured lease before the release command, with its age reported.
This cannot recover the first sensor ray that wrote an occupied cell.
"""
import argparse
from collections import Counter
from dataclasses import asdict
import io
import json
from pathlib import Path

from connection_replay_inputs import boundary_bytes, digest


def name(row):
    return row.get('boundary') or row['file'].split('_',1)[1].removesuffix('.gz')


def identity_key(value):
    return tuple(str(value[k]) for k in ('epoch','map_revision','observed_revision',
        'last_integrated_stamp_ns','geometry_hash','config_digest','clock_domain'))


def leases(folder, rows):
    from rclpy.serialization import deserialize_message
    from uld_occ_observer.srv import GetSnapshot
    from luggage_mapping.observer import identity_record
    result=[]
    for i,row in enumerate(rows):
        if name(row)=='observer_get_snapshot_response':
            lease=deserialize_message(boundary_bytes(folder,row),GetSnapshot.Response)
            if lease.status=='OK':
                result.append(dict(index=i,identity=identity_record(lease.identity),
                    handle=lease.handle,generation=lease.validity.generation,row=row))
    for n,item in enumerate(result):
        item['rows']=rows[item['index']:result[n+1]['index'] if n+1<len(result) else len(rows)]
        item['complete']=any(name(r)=='observer_read_cells_response' for r in item['rows'])
    return result


def restore(folder, lease, config, revision, request_id, blobs):
    import numpy as np
    from rclpy.serialization import deserialize_message
    from uld_occ_observer.srv import ReadCells,ReadSurface,ReadCargoGeometry
    from luggage_mapping.observer import identity_record,assemble_snapshot
    types=dict(observer_read_cells=ReadCells,observer_read_surface=ReadSurface,read_cargo_geometry=ReadCargoGeometry)
    measured=[]
    if any(name(row).startswith('observer_read_measured_top_') for row in lease['rows']):
        from uld_occ_observer.srv import ReadMeasuredTop
        types['observer_read_measured_top']=ReadMeasuredTop
    pending={};states=bytearray();sources=bytearray();odds=[];columns=[];cargo=();under=();refs=[]
    for row in lease['rows']:
        kind=name(row); stem,_,suffix=kind.rpartition('_')
        if stem not in types or suffix not in ('request','response'):continue
        cls=getattr(types[stem],suffix.title())
        obj=deserialize_message(boundary_bytes(folder,row),cls)
        if suffix=='request':
            if stem in pending:raise ValueError('OVERLAPPING_MAP_RPC')
            pending[stem]=obj;continue
        query=pending.pop(stem)
        if query.handle!=lease['handle']:continue
        if obj.status!='OK' or identity_key(identity_record(obj.identity))!=identity_key(lease['identity']):
            raise ValueError('MAP_PAGE_IDENTITY_MISMATCH')
        refs.append(dict(path=str(folder/row['file']),sha256=row['sha256']))
        if stem=='read_cargo_geometry':
            cargo=tuple(obj.geometry_json);under=tuple(obj.sensor_free_indices_under_cargo);continue
        if stem=='observer_read_measured_top':
            n=len(obj.measured_top_z)
            if not n or len(obj.has_measured_top)!=n or query.cursor!=len(measured) or obj.next_cursor!=len(measured)+n or obj.done!=(obj.next_cursor==config.dimensions_xyz[0]*config.dimensions_xyz[1]):
                raise ValueError('MEASURED_PAGE_COVERAGE_OR_ORDER')
            measured.extend(zip(obj.has_measured_top,obj.measured_top_z))
            continue
        values=obj.states if stem=='observer_read_cells' else obj.x
        target=states if stem=='observer_read_cells' else columns
        expected=config.dimensions_xyz[0]*config.dimensions_xyz[1]
        if stem=='observer_read_cells':expected*=config.dimensions_xyz[2]
        if query.cursor!=len(target) or obj.next_cursor!=len(target)+len(values) or obj.done!=(obj.next_cursor==expected):
            raise ValueError('MAP_PAGE_COVERAGE_OR_ORDER')
        if stem=='observer_read_cells':
            if tuple(query.begin)!=(0,0,0) or tuple(query.end)!=config.dimensions_xyz:
                raise ValueError('FULL_MAP_REQUIRED')
            if len(obj.evidence_sources)!=len(values) or len(obj.log_odds)!=len(values):
                raise ValueError('MAP_PAGE_FIELD_LENGTH')
            states.extend(obj.states);sources.extend(obj.evidence_sources);odds.extend(obj.log_odds)
        else:
            fields=('x','y','active_count','known_count','has_occupied','top_z')
            if any(len(getattr(obj,f))!=len(values) for f in fields):raise ValueError('SURFACE_FIELD_LENGTH')
            columns.extend(dict(zip(fields,v)) for v in zip(*(getattr(obj,f) for f in fields)))
    if 'observer_read_measured_top' in types:
        nx,ny,_=config.dimensions_xyz
        if len(measured)!=nx*ny or 'observer_read_measured_top' in pending:
            raise ValueError('MEASURED_PAGE_INCOMPLETE')
        for column in columns:
            present,z=measured[column['y']*nx+column['x']]
            column.update(has_measured_top=present,measured_top_z=z)
    snapshot=assemble_snapshot(config,lease['identity'],lease['generation'],columns,states,
        scene_revision=revision,request_id=request_id,evidence_sources=sources,
        cargo_geometry_json=cargo,cargo_sensor_free_indices=under)
    # Content-address the lossless arrays; CDR sources remain in their original archive.
    stream=io.BytesIO();np.savez_compressed(stream,states=np.frombuffer(states,dtype='uint8'),
        evidence_sources=np.frombuffer(sources,dtype='uint8'),log_odds=np.asarray(odds,dtype='float32'))
    raw=stream.getvalue(); path=blobs/(digest(raw)+'.npz')
    if not path.exists():path.write_bytes(raw)
    with np.load(path,allow_pickle=False) as restored:
        if restored['states'].tobytes()!=states or restored['evidence_sources'].tobytes()!=sources:
            raise ValueError('MAP_ARRAY_RESTORE_MISMATCH')
    return dict(source=asdict(snapshot.source),dimensions=list(config.dimensions_xyz),
        descriptor=config.descriptor(),resolution_m=config.resolution_m,
        array_blob=str(path),array_sha256=digest(raw),states_sha256=digest(states),
        cargo_geometry_json=list(cargo),cargo_sensor_free_indices=list(under),
        surface_sha256=digest(snapshot.surface.record_json),original_boundaries=refs,
        capture_monotonic_ns=lease['row']['monotonic_ns'],
        page_coverage_ratio=1.,conflicting_pages=0,assembly='production_assemble_snapshot_passed',
        state_counts=dict(Counter(states)),source_counts=dict(Counter(sources)))


def recover(run,output):
    from luggage_mapping.observer import ObserverConfiguration
    output.mkdir(parents=True,exist_ok=False);blobs=output/'blobs';blobs.mkdir()
    launch=json.loads((run/'runtime/launch.json').read_text())
    config=ObserverConfiguration.load(launch['map_owner']['geometry_file'],launch['map_owner']['config_file'])
    prep=run/'runtime/prepare';journal=[json.loads(l) for l in (prep/'boundaries.jsonl').read_text().splitlines()]
    prepare_leases=leases(prep,journal)
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import PrepareJointOperationV2
    starts=[]
    for row in journal:
        if row['boundary']=='prepare_request':
            query=deserialize_message(boundary_bytes(prep,row),PrepareJointOperationV2.Request)
            starts.append(dict(id=query.request_id,stamp=row['monotonic_ns']))
    cases=[];errors=[]
    for box,folder in enumerate(sorted(p for p in (run/'runtime/execution').iterdir() if p.is_dir() and '_skip_' not in p.name),1):
        rows=json.loads((folder/'manifest.json').read_text())['records']
        case=dict(box=box,execution_folder=str(folder),moments={},errors=[])
        try:
            release=next(r for r in rows if name(r)=='confirm_release_request')
            top_rows=[r for r in rows if name(r)=='explore_side_completion.json']
            top=json.loads(boundary_bytes(folder,top_rows[-1]))
            if not top['top_accepted'] or top['exit_reason']!='TOP_ACCEPTED_FRESH':
                raise ValueError('TOP_ACCEPTANCE_NOT_RECORDED')
            available=[l for l in leases(folder,rows) if l['complete']]
            before=[l for l in available if max(r['monotonic_ns'] for r in l['rows']
                if name(r)=='observer_read_cells_response')<release['monotonic_ns']]
            accepted=[l for l in available if identity_key(l['identity'])==identity_key(top['source'])]
            if not before or not accepted:raise ValueError('EXACT_MOMENT_LEASE_MISSING')
            for moment,lease in [('pre_release',before[-1]),('top_accepted',accepted[-1])]:
                restored=restore(folder,lease,config,launch['scene_revision'],starts[box-1]['id'],blobs)
                if moment=='top_accepted' and restored['source']['content_sha256']!=top['source']['content_sha256']:
                    raise ValueError('TOP_ACCEPTED_CONTENT_HASH_MISMATCH')
                case['moments'][moment]=restored
            case['pre_release_age_wall_s']=(release['monotonic_ns']-before[-1]['row']['monotonic_ns'])/1e9
            case['release_monotonic_ns']=release['monotonic_ns'];case['top_receipt']=dict(path=str(folder/top_rows[-1]['file']),sha256=top_rows[-1]['sha256'])
            if box<len(starts):
                next_lease=next(l for l in prepare_leases if l['row']['monotonic_ns']>starts[box]['stamp'])
                case['moments']['next_prepare']=restore(prep,next_lease,config,launch['scene_revision'],starts[box]['id'],blobs)
            else:case['next_prepare_status']='not_applicable_no_sixth_box'
        except Exception as error:
            case['errors'].append(type(error).__name__+':'+str(error));errors.append(dict(box=box,error=str(error)))
        cases.append(case)
    report=dict(source=str(run),execution_authorized=False,cases=cases,errors=errors,
        first_ray_attribution='not_recovered_by_snapshot_restore',
        scope='Exact captured pre-release lease, accepted-top lease, and following first prepare lease. No interpolation.')
    (output/'map_moments.json').write_text(json.dumps(report,indent=2)+'\n')
    return dict(cases=len(cases),moments=sum(len(c['moments']) for c in cases),errors=errors)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();print(json.dumps(recover(args.run.resolve(),args.output.resolve())))
