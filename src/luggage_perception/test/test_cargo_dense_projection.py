"""Actual query lifecycle/CDRs for generation-scoped dense projection reuse.

Analytical occupancy fixtures test read contracts; they are not sensor evidence.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import FrozenInstanceError,replace
from pathlib import Path
from types import SimpleNamespace
import hashlib
import json
import os
import threading

import pytest
from rclpy.serialization import serialize_message
from luggage_msgs import srv
from luggage_perception.cargo_map_query import QueryError,QueryIdentity,QueryPage
from luggage_perception.cargo_map_query_adapter import QuerySnapshotRegistry
from luggage_perception.cargo_dense_projection import DenseProjection
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.occupancy_map_store import OccupancyMapStore,MapUpdate,UpdateKind
from test_cargo_map_query_service import Node,MapQueryService,invoke,request


class Case:
    def __init__(self,folder):
        self.folder=folder;folder.mkdir(parents=True,exist_ok=False)
        self.store=OccupancyMapStore(CargoVolumeMapper((.31,)*3,(0.,0.,.155),0.,.05),epoch='dense-epoch')
        self.service=MapQueryService(Node(),self.store,object())
        self.actions=[];self.calls=[]

    def publish_occupied(self,voxel):
        self.actions.append(dict(mark_occupied=list(voxel)))
        self.store.mapper.mark_occupied_voxel(*voxel,label=3,instance_id=17)
        self.store._snapshot=self.store._build_snapshot()

    def call(self,name,kind,req):
        index=len(self.calls);self.calls.append(name)
        (self.folder/('%03d_request.cdr'%index)).write_bytes(serialize_message(req))
        result=invoke(getattr(self.service,name),kind,req)
        (self.folder/('%03d_response.cdr'%index)).write_bytes(serialize_message(result))
        return result

    def acquire(self):
        result=self.call('summary',srv.GetCargoMapSummaryV2,request(srv.GetCargoMapSummaryV2,release=False))
        assert result.meta.status=='OK'
        return result

    def query(self,kind,handle,*,release=False):
        q=request(kind,release=release);q.query.use_current=False
        q.query.snapshot_token=handle.meta.snapshot_token;q.query.expected_identity=handle.meta.identity
        return q

    def dense(self,handle,*,cursor='',limit=7):
        q=self.query(srv.QueryCargoCellsDenseV2,handle);q.query.limit=limit;q.query.cursor=cursor
        return self.call('dense',srv.QueryCargoCellsDenseV2,q)

    def release(self,handle):
        return self.call('summary',srv.GetCargoMapSummaryV2,self.query(srv.GetCargoMapSummaryV2,handle,release=True))

    def data(self):
        with self.store.acquire_query_snapshot() as handle:return handle._data()

    def finish(self):
        (self.folder/'owner_states.bin').write_bytes(bytes(self.store.mapper._grid))
        (self.folder/'owner_active.bin').write_bytes(bytes(self.store.mapper._active))
        (self.folder/'case.json').write_text(json.dumps(dict(workload='analytical .31m cube/.05m grid',
            actions=self.actions,calls=self.calls,resources=dict(self.store._query_registry.resource_summary())),indent=2)+'\n')


@pytest.fixture
def case(tmp_path,request):
    root=Path(os.environ.get('DENSE_CACHE_EVIDENCE',str(tmp_path)))
    folder=root/hashlib.sha256(request.node.nodeid.encode()).hexdigest()[:16]
    result=Case(folder)
    try:yield result
    finally:result.finish()


def test_pages_and_new_tokens_share_one_projection(case):
    c=case;c.publish_occupied((1,1,1))
    before=bytes(c.store.mapper._grid),bytes(c.store.mapper._active),c.store.identity
    handle=c.acquire();cursor='';states=bytearray();active=bytearray();pages=[]
    while True:
        page=c.dense(handle,cursor=cursor);assert page.meta.status=='OK';pages.append(page)
        states.extend(page.states);active.extend(page.active)
        if page.meta.complete:break
        cursor=page.meta.next_cursor
    assert len(pages)>2 and bytes(states)==before[0] and bytes(active)==before[1]
    assert pages[0].meta.examined_cells==sum(before[1]) and pages[0].meta.examined_blocks>0
    assert all(p.meta.examined_cells==p.meta.examined_blocks==0 for p in pages[1:])
    second=c.acquire();warm=c.dense(second)
    assert warm.meta.examined_cells==warm.meta.examined_blocks==0
    assert before==(bytes(c.store.mapper._grid),bytes(c.store.mapper._active),c.store.identity)
    summary=c.store._query_registry.resource_summary()
    assert summary['dense_cached_bytes']==2*len(before[0])
    assert summary['dense_cached_bytes']<=summary['dense_reserved_bytes']
    c.release(handle);c.release(second)
    assert c.store._query_registry.resource_summary()['sessions']==0


def test_old_generation_remains_immutable_until_retirement(case):
    c=case;old=c.acquire();original=c.dense(old,limit=1024)
    c.publish_occupied((1,1,1));new=c.acquire();fresh=c.dense(new,limit=1024)
    assert fresh.meta.examined_blocks>0 and bytes(fresh.states)==bytes(c.store.mapper._grid)
    assert bytes(fresh.states)!=bytes(original.states)
    retained=c.dense(old,limit=1024)
    assert bytes(retained.states)==bytes(original.states) and retained.meta.examined_blocks==0
    assert c.store._query_registry.resource_summary()['dense_cached_bytes']==4*len(original.states)
    c.publish_occupied((2,2,2))
    retained=c.dense(old,limit=1024)
    assert retained.meta.status=='OK' and bytes(retained.states)==bytes(original.states)
    summary=c.store._query_registry.resource_summary()
    assert summary['dense_cache_generations']==summary['retained_generations']==3
    assert summary['dense_cached_bytes']==4*len(original.states)
    c.release(old)
    assert c.dense(old).meta.status=='SNAPSHOT_EXPIRED'
    summary=c.store._query_registry.resource_summary()
    assert summary['dense_cache_generations']==summary['retained_generations']==2
    assert summary['dense_cached_bytes']==2*len(original.states)
    c.release(new)


def test_cache_hits_do_not_extend_original_five_second_token(case):
    clock=SimpleNamespace(now=0)
    r=QuerySnapshotRegistry(clock_ns=lambda:clock.now);r.publish(case.data())
    old=r.open();old.query_dense(QueryPage(7))
    clock.now=4_999_999_999
    assert r.resume(old._token,old.identity).query_dense(QueryPage(7)).examined_cells==0
    clock.now=5_000_000_000
    with pytest.raises(QueryError,match='SNAPSHOT_EXPIRED'):r.resume(old._token,old.identity)
    fresh=r.open()
    assert fresh.query_dense(QueryPage(7)).examined_cells==0
    fresh.close();assert r.resource_summary()['sessions']==0


def test_reset_and_unavailable_retire_dense_projection_roots(case):
    c=case;old=c.acquire();c.dense(old)
    assert c.store._query_registry.resource_summary()['dense_cached_bytes']>0
    assert c.store.apply_update(MapUpdate(operation_id='reset',kind=UpdateKind.RESET)).accepted
    assert c.dense(old).meta.status=='SNAPSHOT_EXPIRED'
    r=c.store._query_registry
    assert r.resource_summary()['dense_cached_bytes']==0
    current=c.acquire();c.dense(current)
    assert r.resource_summary()['dense_cached_bytes']>0
    r.unavailable();summary=r.resource_summary()
    assert summary['dense_cached_bytes']==summary['dense_reserved_bytes']==summary['sessions']==0
    assert summary['dense_cache_generations']==summary['retained_generations']==0


def test_parallel_build_shares_value_without_blocking_summary_or_publish(case,monkeypatch):
    r=QuerySnapshotRegistry(clock_ns=lambda:0);data=case.data();assert r.publish(data)
    first,second,summary=r.open(),r.open(),r.open()
    started=threading.Event();release=threading.Event();builds=[]
    original=DenseProjection.build
    def paused(cls,data):
        builds.append(data.identity);started.set()
        assert release.wait(2.),'test-controlled projection build was not released'
        return original(data)
    monkeypatch.setattr(DenseProjection,'build',classmethod(paused))
    with ThreadPoolExecutor(max_workers=3) as pool:
        a=pool.submit(first.query_dense,QueryPage(7));assert started.wait(1.)
        b=pool.submit(second.query_dense,QueryPage(7))
        assert pool.submit(summary.summary).result(timeout=1.).status=='OK'
        updated=replace(data,identity=QueryIdentity(data.identity.epoch,data.identity.revision+1,'new-content','new-voxel'))
        assert pool.submit(r.publish,updated).result(timeout=1.)
        release.set();pa,pb=a.result(timeout=2.),b.result(timeout=2.)
    assert pa.states==pb.states and pa.active==pb.active
    assert len(builds)==1
    assert sorted((pa.examined_blocks,pb.examined_blocks))[0]==0
    for handle in (first,second,summary):handle.close()
    assert r.resource_summary()['sessions']==0


def test_publication_reserves_both_planes_for_both_generations(monkeypatch):
    from luggage_perception import cargo_map_query_adapter as adapter
    cells=24;columns=6
    data=SimpleNamespace(identity=QueryIdentity('epoch',1,'content','voxel'),grid=SimpleNamespace(shape=(2,3,4)),
        owner_evidence_bytes=0,sensor_blocks=(),box_blocks=(),summary_values={'label_distribution':{}},
        blocks=(),surface_projection=None,distance_index=None)
    r=QuerySnapshotRegistry(clock_ns=lambda:0);assert r.publish(data)
    assert r.resource_summary()['conservative_retained_bytes']==128*1024+2*cells+384*columns
    second=SimpleNamespace(**{**vars(data),'identity':QueryIdentity('epoch',2,'content2','voxel2')})
    required=128*1024+4*cells+2*384*columns
    monkeypatch.setattr(adapter,'MAX_RETAINED_BYTES',required-1)
    assert not r.publish(second)
    summary=r.resource_summary()
    assert summary['index_error']=='RESOURCE_LIMIT' and summary['requested_publication_bytes']==required
    assert summary['dense_cache_generations']==1 and summary['dense_cached_bytes']==0
    assert summary['dense_reserved_bytes']==2*cells


def test_mutating_client_response_cannot_change_projection_or_primary(case):
    c=case;handle=c.acquire();first=c.dense(handle,limit=1024)
    original_states,original_active=bytes(first.states),bytes(first.active)
    first.states[0]=2;first.active[0]=0
    repeated=c.dense(handle,limit=1024)
    assert bytes(repeated.states)==original_states and bytes(repeated.active)==original_active
    assert bytes(c.store.mapper._grid)==original_states
    assert bytes(c.store.mapper._active)==original_active
    c.release(handle)


def test_cross_identity_cursor_is_rejected_before_new_projection_build(case):
    c=case;old=c.acquire();page=c.dense(old)
    assert page.meta.next_cursor
    c.publish_occupied((1,1,1));new=c.acquire()
    before=c.store._query_registry.resource_summary()['dense_cached_bytes']
    bad=c.dense(new,cursor=page.meta.next_cursor)
    assert bad.meta.status=='INVALID_CURSOR'
    assert c.store._query_registry.resource_summary()['dense_cached_bytes']==before
    c.release(old);c.release(new)
