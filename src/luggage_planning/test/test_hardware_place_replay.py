"""Captured attachment and planning context must agree before ROS dispatch."""
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace
import pytest
from luggage_msgs.msg import OperationMapSourceV2
from luggage_msgs.srv import ComputePlacementV2, SelectPlacePathV2, VacuumCommandV2
from luggage_mapping.source import map_source_from_message
from luggage_planning.attachment.attachment_frame_adapters import handle_vacuum_command_v2
from luggage_planning.deploy.hardware_place_planning import plan_attached_box
from luggage_planning.deploy.hardware_place_replay import replay_place
from luggage_planning.deploy.typed_driver_adapter import TypedDriverAdapter
from test_hardware_place_planning import bound_adapter, inputs
from test_attachment_revision_propagation import _request, _tool, LIVE
from test_placement_prior_requests import placement_source


def capture():
    attachment,kwargs=inputs()
    calls=[]
    adapter=bound_adapter(kwargs['surface'],kwargs['selected_choice'].slot,calls)
    plan_attached_box(adapter,attachment,**kwargs)
    response=handle_vacuum_command_v2(_request(LIVE),VacuumCommandV2.Response(),
        scene_revision=LIVE,generation=2,
        resolve_tool=lambda stamp:_tool(LIVE,position=[-.995,0.,1.107]),
        backend=SimpleNamespace(attach=lambda payload:(True,'ok')))
    return calls[0],response,kwargs['prior']


def replay_adapter(source, calls, compute_slot):
    """Real encoders with dispatch stubbed; replay itself must bind the source."""
    adapter=object.__new__(TypedDriverAdapter)
    adapter._compute=object()
    adapter._select=object()
    def dispatch(client,request,timeout):
        assert map_source_from_message(request.map_source)==source
        if client is adapter._compute:
            assert request.expected_map_revision==source.map_revision
            assert request.geometry_hash==source.geometry_hash
            return ComputePlacementV2.Response(success=True,candidates=[deepcopy(compute_slot)])
        assert client is adapter._select
        calls.append(deepcopy(request))
        return SelectPlacePathV2.Response(success=True,slot_index=0)
    adapter._call=dispatch
    return adapter


def test_replay_uses_actual_attachment_and_preserves_bound_target():
    request,response,prior=capture()
    calls=[]
    source=placement_source(request.surface)
    adapter=replay_adapter(source,calls,prior.choices[0].slot)
    result=replay_place(adapter,request,response,attachment_request=_request(LIVE),scene_revision=LIVE,
                        live_map_source=source,prior=prior,choice_index=0)
    assert result.success and len(calls)==1
    assert calls[0]==request


def test_independent_live_source_does_not_change_the_sent_request():
    request,response,prior=capture()
    calls=[]
    recorded=map_source_from_message(request.map_source)
    drifted=replace(recorded,observed_revision=recorded.observed_revision+5,
                    last_integrated_stamp_ns=recorded.last_integrated_stamp_ns+5)
    adapter=replay_adapter(recorded,calls,prior.choices[0].slot)
    result=replay_place(adapter,request,response,attachment_request=_request(LIVE),scene_revision=LIVE,
                        live_map_source=drifted,prior=prior,choice_index=0)
    assert result.success
    assert calls[0]==request


@pytest.mark.parametrize('change',[
    'recorded_source_unbound','live_source_absent','live_source_not_typed',
    'map_version_conflict','scene_switch','content_mismatch','epoch_mismatch'])
def test_map_source_disagreement_rejected_before_dispatch(change):
    request,response,prior=capture()
    live=placement_source(request.surface)
    if change=='recorded_source_unbound':
        request.map_source=OperationMapSourceV2()
    elif change=='live_source_absent':
        live=None
    elif change=='live_source_not_typed':
        live=request.map_source
    elif change=='map_version_conflict':
        live=replace(live,map_revision=live.map_revision+1)
    elif change=='scene_switch':
        live=replace(live,scene_revision='other')
    elif change=='content_mismatch':
        live=replace(live,content_sha256='c'*64)
    elif change=='epoch_mismatch':
        live=replace(live,epoch='4')
    def refuse(**kw):pytest.fail('must not dispatch')
    adapter=SimpleNamespace(compute_placement=refuse,select_place_path=refuse)
    with pytest.raises(ValueError):
        replay_place(adapter,request,response,attachment_request=_request(LIVE),scene_revision=LIVE,
                     live_map_source=live,prior=prior,choice_index=0)


@pytest.mark.parametrize('change',['scene','start_frame','attachment','stamp','size','missing_measurement','choice'])
def test_inconsistent_capture_rejected_before_dispatch(change):
    request,response,prior=capture()
    choice=0
    if change=='scene':request.surface.identity.scene_revision='other'
    if change=='start_frame':request.start_tcp.identity.frame_id='world'
    if change=='attachment':response.measured_grasp.pose.position.x+=.01
    if change=='stamp':response.measured_grasp.identity.stamp_ns+=1
    if change=='size':response.attached_box_wdh=[.1,.2,.3]
    if change=='missing_measurement':response.has_measured_attachment=False
    if change=='choice':choice=10
    adapter=SimpleNamespace(select_place_path=lambda **kw:pytest.fail('must not dispatch'))
    with pytest.raises(ValueError):
        replay_place(adapter,request,response,attachment_request=_request(LIVE),scene_revision=LIVE,
                     live_map_source=placement_source(request.surface),prior=prior,choice_index=choice)


def test_attachment_response_cannot_be_rebound_to_another_request():
    request,response,prior=capture()
    attach_request=_request(LIVE)
    attach_request.request_id='other'
    with pytest.raises(ValueError,match='identity mismatch'):
        replay_place(None,request,response,attachment_request=attach_request,
                     scene_revision=LIVE,live_map_source=placement_source(request.surface),
                     prior=prior,choice_index=0)
