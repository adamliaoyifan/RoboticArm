"""Actual IK adapter controls with deterministic futures and a controlled clock."""
import json
from types import SimpleNamespace as NS

from luggage_msgs.srv import RefineSnapshotToolTargetV2
from luggage_planning.joint_operation import ik
from luggage_planning.placement_prior.contracts import Transform


def make_port(monkeypatch, *, timeout=False):
    clock=[0.]
    monkeypatch.setattr(ik.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(ik.time,'monotonic_ns',lambda:int(clock[0]*1e9))
    class Event:
        def set(self):pass
        def wait(self,duration):
            clock[0]+=.01
            if timeout:clock[0]=2.
            return not timeout
    monkeypatch.setattr(ik.threading,'Event',Event)
    requests=[];records=[]
    class Future:
        def __init__(self,request):self.request=request
        def done(self):return not timeout
        def add_done_callback(self,callback):
            if not timeout:callback(self)
        def result(self):
            r=self.request
            return RefineSnapshotToolTargetV2.Response(request_id=r.request_id,
                snapshot_id=r.snapshot_id,model_sha256=r.model_sha256,scene_sha256=r.scene_sha256,
                success=False,complete=True,reason='NO_VALID_IK',elapsed_s=.001)
    def call(request):requests.append(request);return Future(request)
    client=NS(service_is_ready=lambda:True,call_async=call)
    node=NS(create_client=lambda *args:client)
    port=ik.NativeSnapshotIKPort(node,NS(model_sha256='model'),recorder=lambda kind,value:records.append((kind,value)))
    return port,requests,records


def invoke(port):
    snapshot=NS(model_hash='model',identity=('snapshot',),scene_cdr=b'scene')
    return port.refine(snapshot,Transform((0.,0.,0.),(0.,0.,0.,1.)),(0.,)*6,
                       request_id='candidate-local-1',deadline=1.,cancelled=lambda:False)


def test_repeated_candidate_local_ids_are_unique_on_actual_wire(monkeypatch):
    port,requests,records=make_port(monkeypatch)
    assert invoke(port).reason==invoke(port).reason=='NO_VALID_IK'
    assert len({r.request_id for r in requests})==2
    terminals=[json.loads(value) for kind,value in records if kind=='terminal']
    assert [t['request_id'] for t in terminals]==[r.request_id for r in requests]
    assert all(t['response_received'] and t['reason']=='NO_VALID_IK' for t in terminals)


def test_expired_call_records_terminal_without_fabricated_response(monkeypatch):
    port,requests,records=make_port(monkeypatch,timeout=True)
    assert invoke(port).reason=='CANCELLED_OR_DEADLINE'
    assert [kind for kind,_ in records]==['request','terminal']
    terminal=json.loads(records[-1][1])
    assert terminal['response_received'] is False and terminal['end_monotonic_ns']>terminal['start_monotonic_ns']
    # Advancing the caller deadline is not permission to overlap an unfinished RPC.
    monkeypatch.setattr(ik.time,'monotonic',lambda:0.)
    assert invoke(port).reason=='IK_BACKEND_BUSY' and len(requests)==1
