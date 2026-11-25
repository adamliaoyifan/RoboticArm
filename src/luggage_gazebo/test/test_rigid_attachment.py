"""Dynamics change preserves every existing collision and visual element."""
import xml.etree.ElementTree as ET
from luggage_gazebo.rigid_attachment import dynamic_carry_sdf


def test_dynamic_carry_retains_all_geometry_and_contact_masks():
    original='''<sdf><model name="measured-identity"><static>true</static><link name="body">
      <visual name="skin"><geometry><box><size>1 2 3</size></box></geometry></visual>
      <collision name="rim"><geometry><box><size>1 2 3</size></box></geometry>
      <surface><contact><collide_bitmask>254</collide_bitmask></contact></surface></collision>
      </link></model></sdf>'''
    before=ET.fromstring(original);after=ET.fromstring(dynamic_carry_sdf(original))
    assert after.findtext('model/static')=='false'
    assert after.findtext('model/link/gravity')=='false'
    for kind in ['collision','visual']:
        assert ET.tostring(before.find('model/link/'+kind))==ET.tostring(after.find('model/link/'+kind))


import json
import subprocess
import time
from types import SimpleNamespace
import pytest
from luggage_gazebo.rigid_attachment import FortressRigidAttachment
from luggage_gazebo.attachment_worker import AttachmentWorker


def adapter(tmp_path):
    return FortressRigidAttachment('world', 'robot', evidence_dir=tmp_path, helper='/native/probe')


def native_result(**overrides):
    result = dict(success=True, parent_model_id='1', parent_link_id='2',
                  child_model_id='3', child_link_id='4', reason='confirmed')
    result.update(overrides)
    return SimpleNamespace(returncode=0, stdout=json.dumps(result), stderr='native diagnostics')


def test_unknown_result_is_sticky_and_full_stderr_is_preserved(monkeypatch, tmp_path):
    calls = []
    def invoke(command, **kwargs):
        calls.append(command)
        return SimpleNamespace(returncode=0, stdout='', stderr='Service call timed out\n')
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( invoke))
    owner = adapter(tmp_path)
    owner.reserve('box')
    with pytest.raises(RuntimeError, match='Service call timed out'):
        owner.attach('box')
    with pytest.raises(RuntimeError):
        owner.attach('box')
    with pytest.raises(RuntimeError):
        owner.reserve('box')
    assert len(calls) == 1
    assert owner.pending_model == 'box' and owner.attached_model is None
    assert json.loads((tmp_path/'box/attach/process.json').read_text())['stderr'] == 'Service call timed out\n'


def test_native_confirmation_after_ambiguous_rpc_is_admitted(monkeypatch, tmp_path):
    calls = []
    def invoke(command, **kwargs):
        calls.append(command)
        return native_result(rpc_received=False)
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( invoke))
    owner = adapter(tmp_path); owner.reserve('box'); owner.attach('box')
    assert owner.attached_model == 'box'
    owner.detach('box')
    assert owner.pending_model is None and owner.attached_model is None
    assert len(calls) == 2 and calls[1][-4:] == ['1','2','3','4']


@pytest.mark.parametrize('reason', ['RECONCILIATION_DEADLINE','ENTITY_IDENTITY_CHANGED',
                                  'DUPLICATE_CHILD_JOINT','BASELINE_UNAVAILABLE'])
def test_native_refusal_never_authorizes_carry(monkeypatch, tmp_path, reason):
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( lambda *a, **k: native_result(success=False, reason=reason)))
    owner = adapter(tmp_path); owner.reserve('box')
    with pytest.raises(RuntimeError, match=reason): owner.attach('box')
    assert owner.attached_model is None and owner.pending_model == 'box'


def test_expired_shared_budget_does_not_invoke_native(monkeypatch, tmp_path):
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( lambda *a, **k: pytest.fail('deadline must prevent command')))
    owner = adapter(tmp_path); owner.reserve('box')
    with pytest.raises(RuntimeError, match='PRODUCER_DEADLINE'):
        owner.attach('box', deadline=time.monotonic()-1)
    assert owner.pending_model == 'box'


def test_helper_timeout_preserves_partial_diagnostics_and_ownership(monkeypatch, tmp_path):
    def timeout(command, **kwargs):
        raise subprocess.TimeoutExpired(command, kwargs['timeout'], output=b'partial', stderr=b'late')
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( timeout))
    owner = adapter(tmp_path); owner.reserve('box')
    with pytest.raises(RuntimeError, match='helper_deadline'): owner.attach('box')
    record = json.loads((tmp_path/'box/attach/process.json').read_text())
    assert record['stdout'] == 'partial' and record['stderr'] == 'late'
    assert owner.pending_model == 'box'


def test_restart_cannot_repeat_reserved_model(tmp_path):
    adapter(tmp_path).reserve('box')
    with pytest.raises(FileExistsError): adapter(tmp_path).reserve('box')


def test_unreserved_attach_and_wrong_release_are_rejected(tmp_path):
    owner = adapter(tmp_path)
    with pytest.raises(RuntimeError): owner.attach('box')
    with pytest.raises(RuntimeError): owner.detach('box')


def test_failed_detach_keeps_identity_and_relation(monkeypatch, tmp_path):
    replies = iter([native_result(), native_result(success=False, reason='RELEASE_IDENTITY_CHANGED')])
    monkeypatch.setattr(AttachmentWorker, 'run', staticmethod( lambda *a, **k: next(replies)))
    owner = adapter(tmp_path); owner.reserve('box'); owner.attach('box')
    with pytest.raises(RuntimeError, match='RELEASE_IDENTITY_CHANGED'): owner.detach('box')
    assert owner.attached_model == 'box' and owner.pending_model == 'box'


def test_restart_preserves_clear_fence_until_confirmed_release(monkeypatch, tmp_path):
    owner=adapter(tmp_path);owner.reserve('box')
    assert adapter(tmp_path).blocks_replacement('box')
    monkeypatch.setattr(AttachmentWorker,'run',staticmethod(lambda *a,**k:native_result()))
    owner.attach('box');owner.detach('box')
    assert not adapter(tmp_path).blocks_replacement('box')
    adapter(tmp_path).require_replaceable('box')


def test_callback_rejects_duplicate_before_entity_replacement(monkeypatch,tmp_path):
    import importlib.util
    import threading
    from pathlib import Path
    path=Path(__file__).resolve().parents[1]/'scripts/pickup_box_spawner_node.py'
    spec=importlib.util.spec_from_file_location('rigid_spawner_control',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    node=object.__new__(module.PickupBoxSpawner)
    node._carry_transition_lock=threading.Lock()
    node._rigid_attachment=adapter(tmp_path);node._rigid_attachment.reserve('box')
    from luggage_gazebo.carry_transition import CarryTransitionCoordinator
    node._carry_transitions=CarryTransitionCoordinator(node._rigid_attachment)
    node._current_model='box';node._spawn_size=[.3,.4,.2]
    node._spawn_mass=1;node._spawn_visual='mesh'
    node._box_sdf=lambda *a,**k:'<sdf><model name="box"><static>true</static><link name="suitcase_link"/></model></sdf>'
    from luggage_gazebo import entity_replacement
    monkeypatch.setattr(entity_replacement,'replace_entity',lambda **k:pytest.fail('must not replace reserved child'))
    response=node.handle_set_p04_carry_filter(SimpleNamespace(data=True),SimpleNamespace())
    assert not response.success and response.message=='RIGID_ATTACHMENT_ALREADY_OWNED'
    assert not node.handle_clear(None,None).success
    assert not node.handle_finalize(None,None).success
    node._carry_transition_lock.acquire()
    try:
        response=node.handle_set_p04_carry_filter(SimpleNamespace(data=True),SimpleNamespace())
        assert not response.success and response.message=='CARRY_TRANSITION_IN_PROGRESS'
    finally:node._carry_transition_lock.release()


@pytest.mark.parametrize('carrying', [True, False])
def test_reconstructed_owner_blocks_both_mask_callbacks_before_replacement(monkeypatch, tmp_path, carrying):
    import importlib.util
    import threading
    from pathlib import Path
    from luggage_gazebo.carry_transition import CarryTransitionCoordinator
    from luggage_gazebo import entity_replacement

    adapter(tmp_path).reserve('box')
    reconstructed = adapter(tmp_path)
    path = Path(__file__).resolve().parents[1]/'scripts/pickup_box_spawner_node.py'
    spec = importlib.util.spec_from_file_location('reconstructed_spawner', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = object.__new__(module.PickupBoxSpawner)
    node._rigid_attachment = reconstructed
    node._carry_transitions = CarryTransitionCoordinator(reconstructed)
    node._carry_transition_lock = threading.Lock()
    node._current_model = 'box'
    node._spawn_size = [.3, .4, .2]
    node._spawn_mass = 1
    node._spawn_visual = 'mesh'
    node._box_sdf = lambda *args, **kwargs: '<sdf><model><static>true</static></model></sdf>'
    monkeypatch.setattr(entity_replacement, 'replace_entity',
                        lambda **kwargs: pytest.fail('persistent ownership must prevent replacement'))
    response = node.handle_set_p04_carry_filter(SimpleNamespace(data=carrying), SimpleNamespace())
    assert not response.success
    assert reconstructed.blocks_replacement('box')
    assert not node.handle_clear(None, None).success
    assert not node.handle_finalize(None, None).success
