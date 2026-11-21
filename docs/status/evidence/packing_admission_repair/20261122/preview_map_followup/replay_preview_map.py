#!/usr/bin/env python3
"""Actual pre-motion lease replay and frozen visibility masks, with no I/O RPC."""
import copy
from concurrent.futures import Future
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from uld_occ_observer.srv import GetSnapshot, ReadCells, ReadSurface, ReleaseSnapshot

from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort

ROOT = Path(__file__).resolve().parent
PRIOR = ROOT.parent/'coupled_view_followup'
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
DRIVER = RUN/'driver'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(name,value):
    (ROOT/name).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


class ArchivedTransport:
    """Call the public production capture consumer with exact archived messages."""

    def __init__(self, records, damage=None):
        self.records = records
        self.damage = damage
        self.reads = []
        self.releases = []

    def create_client(self, service, name):
        transport = self
        class Client:
            def call_async(self, request):
                assert name.endswith('/release_snapshot')
                expected = transport.records['release_snapshot'][0][0]
                assert message_to_ordereddict(request)==message_to_ordereddict(expected)
                transport.releases.append(request.handle)
                future=Future()
                future.set_result(ReleaseSnapshot.Response(status='OK'))
                return future
        client=Client()
        client.name=name
        return client

    def call(self, client, request, deadline, stage, **kwargs):
        name=client.name.rsplit('/',1)[1]
        queue=self.records[name]
        cursor=sum(row['name']==name for row in self.reads)
        assert cursor<len(queue),'UNEXPECTED_REPLAY_REQUEST'
        expected,response,request_file,response_file=queue[cursor]
        assert message_to_ordereddict(request)==message_to_ordereddict(expected),'REQUEST_FIELDS_CHANGED'
        response=copy.deepcopy(response)
        if name=='read_cells' and cursor==0:
            if self.damage=='identity':response.identity.epoch+=1
            if self.damage=='truncated':response.states=response.states[:-1]
        self.reads.append(dict(name=name,request=str(request_file),response=str(response_file),stage=stage))
        return response


def main():
    began=time.monotonic()
    manifest=json.loads((DRIVER/'manifest.json').read_text())
    by_file={row['file']:row for row in manifest['records']}
    wanted=[(10,GetSnapshot,'get_snapshot'),(12,ReadSurface,'read_surface')]
    wanted += [(index,ReadCells,'read_cells') for index in range(14,32,2)]
    wanted += [(32,ReleaseSnapshot,'release_snapshot')]
    records={}
    inputs={str(DRIVER/'manifest.json'):sha(DRIVER/'manifest.json')}
    for index,service,name in wanted:
        request_file=DRIVER/next(k for k in by_file if k.startswith(f'{index:04d}_'))
        response_file=None if name=='release_snapshot' else DRIVER/next(k for k in by_file if k.startswith(f'{index+1:04d}_'))
        for path in [request_file]+([response_file] if response_file else []):
            assert sha(path)==by_file[path.name]['sha256'],'ARCHIVE_BYTES_CHANGED'
            inputs[str(path)]=sha(path)
        request=deserialize_message(request_file.read_bytes(),service.Request)
        response=deserialize_message(response_file.read_bytes(),service.Response) if response_file else None
        records.setdefault(name,[]).append((request,response,request_file,response_file))
    assert max(by_file[path.name]['wall_monotonic'] for entry in records.values() for _,_,rq,rp in entry
               for path in [rq]+([rp] if rp else [])) < by_file['0036_startup_view_camera_info.cdr']['wall_monotonic']
    launch=json.loads((RUN/'runtime/launch.json').read_text())
    owner=launch['map_owner']
    config=ObserverConfiguration.load(owner['geometry_file'],owner['config_file'])
    for path in [Path(owner['geometry_file']),Path(owner['config_file']),RUN/'runtime/launch.json',
                 PRIOR/'coupled_views.json',PRIOR/'domains.json',
                 Path('src/luggage_mapping/luggage_mapping/observer.py')]:inputs[str(path)]=sha(path)
    get_request,lease,*_=records['get_snapshot'][0]
    assert not lease.identity.initialization_id
    provenance=np.concatenate([np.array(row[1].evidence_sources) for row in records['read_cells']])
    assert len(provenance)==np.prod(config.dimensions_xyz) and not (provenance==2).any()
    outcomes=[]
    snapshots=[]
    for damage,expected_reason in [(None,None),('identity','OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
                                   ('truncated','OBSERVER_PAGE_PROGRESS_OR_COMPLETENESS')]:
        transport=ArchivedTransport(records,damage)
        port=ObserverSnapshotPort(transport,configuration=config,call=transport.call,
             max_age_ms=get_request.max_age_ms,static_environment=get_request.allow_stale)
        case_began=time.monotonic()
        try:
            snapshot=port.capture(scene_revision=launch['scene_revision'],request_id='preview-map-replay',
                expected_epoch=get_request.expected_epoch,
                expected_revision=get_request.expected_revision if get_request.exact_revision else None,
                deadline=time.monotonic()+30.,require_latest=False)
        except ValueError as error:
            if expected_reason is None or str(error)!=expected_reason:raise
            outcomes.append(dict(case=damage,status='rejected',reason=str(error),reads=transport.reads,
                                 releases=transport.releases,elapsed_s=time.monotonic()-case_began))
        else:
            assert expected_reason is None,'DAMAGED_CONTROL_ACCEPTED'
            snapshots.append(snapshot)
            assert len(transport.reads)==11
            outcomes.append(dict(case='healthy',status='captured',reads=transport.reads,
                                 releases=transport.releases,elapsed_s=time.monotonic()-case_began))
        assert len(transport.releases)==1,'REPLAY_LEASE_NOT_RELEASED'
    save('controls.json',outcomes)
    assert len(snapshots)==1
    snapshot=snapshots[0]
    nx,ny,nz=snapshot.volume.dimensions_xyz
    states=np.frombuffer(snapshot.volume.states,dtype=np.uint8).reshape(nz,ny,nx)
    active=np.array(snapshot.volume.active,dtype=np.uint8).reshape(nz,ny,nx)
    np.savez_compressed(ROOT/'preview_volume.npz',states=states,active=active,provenance=provenance)
    domains=json.loads((PRIOR/'domains.json').read_text())
    views=json.loads((PRIOR/'coupled_views.json').read_text())
    assert views['complete'] and len(views['cells'])==5
    per_domain={}
    for name,keys in domains['keys'].items():
        indices=np.array(keys,dtype=int)
        values=states[indices[:,2],indices[:,1],indices[:,0]]
        enabled=active[indices[:,2],indices[:,1],indices[:,0]].astype(bool)
        assert enabled.all(),'DOMAIN_GEOMETRY_CHANGED'
        per_domain[name]=dict(count=len(keys),keys=keys,states=values.tolist(),
             unknown=int((values==0).sum()),free=int((values==1).sum()),occupied=int((values==2).sum()),
             unknown_mask=(values==0).astype(int).tolist())
    result=dict(scope='predicted visibility conditioned on actual pre-view map; no predicted free updates',
                execution_layer='public ObserverSnapshotPort.capture with exact no-I/O archived transport',
                source=asdict(snapshot.source),inputs=inputs,
                geometry=dict(dimensions=[nx,ny,nz],resolution_m=snapshot.volume.resolution_m,
                              origin_container=list(snapshot.volume.origin_container)),
                full_volume_counts={name:int((active.astype(bool)&(states==code)).sum())
                                    for name,code in [('unknown',0),('free',1),('occupied',2)]},
                domains=per_domain,cells=[],native_calls=0,actions=0,complete=False)
    for view in views['cells']:
        row=dict(case=view['case'],domains={},per_height=[])
        for name,domain in per_domain.items():
            unknown=np.array(domain['unknown_mask'],dtype=bool)
            base=np.array(views['cells'][0]['domains'][name]['union_mask'],dtype=bool)
            union=np.array(view['domains'][name]['union_mask'],dtype=bool)
            row['domains'][name]=dict(unknown_denominator=domain['unknown'],
                potentially_visible_unknown=int((union&unknown).sum()),
                gained_unknown=int((union&~base&unknown).sum()),lost_unknown=int((base&~union&unknown).sum()),
                sensor_counts={sensor:int((np.array(data['visibility_masks'][name],dtype=bool)&unknown).sum())
                               for sensor,data in view['sensors'].items()},
                already_free_retained=domain['free'],already_occupied_retained=domain['occupied'])
            if name=='volume':
                z=np.array(domain['keys'])[:,2]
                row['per_height']=[dict(iz=int(iz),unknown=int(((z==iz)&unknown).sum()),
                    potential=int(((z==iz)&union&unknown).sum()),
                    gained=int(((z==iz)&union&~base&unknown).sum()),
                    lost=int(((z==iz)&base&~union&unknown).sum())) for iz in sorted(set(z))]
        result['cells'].append(row)
        print(json.dumps(dict(case=row['case'],domains=row['domains'])),flush=True)
    result.update(complete=True,elapsed_s=time.monotonic()-began,controls=outcomes)
    save('preview_gain.json',result)
    print(json.dumps(dict(source=result['source'],full_volume_counts=result['full_volume_counts'],elapsed_s=result['elapsed_s'])))


if __name__=='__main__':main()
