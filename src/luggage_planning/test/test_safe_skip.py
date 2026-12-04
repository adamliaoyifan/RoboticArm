"""Controlled-clock skip/ledger gates, separate from physical return qualification."""
from dataclasses import replace
from types import SimpleNamespace
import pytest

from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt,BoxDisposition
from luggage_planning.joint_operation.safe_skip import (
    SafeSkip,SkipRequest,SkipSafety,RecoveryReceipt,RemovalReceipt,
)


def fixture(held=False):
    clock=SimpleNamespace(now=1.)
    request=SkipRequest('arrival-2','task-2','failed-request','failed-plan' if held else '',20.,
                        'SEARCH_INCOMPLETE',held)
    class Ports:
        def __init__(self):self.calls=[];self.held=held;self.recovery_valid=True;self.release_valid=True
        def stop_and_confirm(self,request):
            self.calls.append('terminal')
            return SkipSafety(True,not self.held,True,'owner-7','fresh-vacuum-and-controller')
        def recover(self,request,safety):
            self.calls.append(('recover',request.deadline))
            self.held=not(self.recovery_valid and self.release_valid)
            return RecoveryReceipt(self.recovery_valid,'return-7',request.failed_plan_digest,safety.owner_token,
                                   True,not self.held,self.release_valid,'controlled return')
        def remove_and_confirm(self,request,safety):
            assert safety.empty_confirmed and not self.held
            self.calls.append('remove')
            return RemovalReceipt(True,'remove-2',request.arrival_id,True,'measured clear')
        def record(self,request,outcome):self.calls.append(('record',outcome.disposition))
    ports=Ports()
    return request,ports,clock,SafeSkip(ports,clock=lambda:clock.now)


def test_pre_pick_skip_is_idempotent_and_requires_empty_and_clear():
    request,ports,_,skip=fixture()
    first=skip.run(request)
    assert first.disposition=='SKIPPED'
    assert skip.run(request) is first
    assert ports.calls==['terminal','remove',('record','SKIPPED')]
    with pytest.raises(ValueError,match='REBOUND'):skip.run(replace(request,deadline=30.))


def test_held_return_preserves_original_deadline_and_confirms_release_before_remove():
    request,ports,_,skip=fixture(True)
    outcome=skip.run(request)
    assert outcome.disposition=='SKIPPED'
    assert ports.calls==['terminal',('recover',20.),'terminal','remove',('record','SKIPPED')]
    assert outcome.recovery.owner_token=='owner-7'


@pytest.mark.parametrize('failure',['return','release','uncertain','nonterminal','budget','placed'])
def test_refused_recovery_or_uncertain_state_cannot_remove(failure):
    request,ports,clock,skip=fixture(True)
    if failure=='return':ports.recovery_valid=False
    if failure=='release':ports.release_valid=False
    if failure=='uncertain':ports.stop_and_confirm=lambda r:SkipSafety(True,False,False,'owner-7','observed')
    if failure=='nonterminal':ports.stop_and_confirm=lambda r:SkipSafety(False,False,True,'owner-7','observed')
    if failure=='budget':clock.now=20.
    if failure=='placed':request=replace(request,physical_placed=True)
    assert skip.run(request).disposition=='FAULT'
    assert 'remove' not in ports.calls


def test_capture_failure_after_removal_cannot_trigger_second_removal():
    request,ports,_,skip=fixture()
    def fail(*args):raise RuntimeError('DISK_FULL')
    ports.record=fail
    first=skip.run(request)
    assert first.disposition=='FAULT' and first.reason.startswith('SKIP_CAPTURE_FAILED')
    assert skip.run(request) is first and ports.calls.count('remove')==1


def loaded(arrival,index):
    return BoxReceipt(arrival,index,'LOADED','receipt-'+arrival,'complete',True,True,True,True,True,
                      measured_dimensions=(.5,.4,.3))


def test_noncontinuous_ledger_excludes_skip_and_incomplete_placement_and_is_idempotent():
    ledger=BoxLedger()
    for i in range(1,5):ledger.present('arrival-'+str(i),i)
    rows=[loaded('arrival-1',1),
        BoxReceipt('arrival-2',2,'SKIPPED','receipt-2','safe skip',motion_terminal=True,
                   empty_confirmed=True,pickup_clear_confirmed=True,removal_receipt='removed-2'),
        loaded('arrival-3',3),BoxReceipt('arrival-4',4,'FAULT','receipt-4','RETREAT_FAILED',physical_placed=True)]
    for row in rows:
        assert ledger.record(row)
        assert not ledger.record(row)
    result=ledger.report()
    assert (result['presented'],result['processed'],result['loaded'],result['skipped'],result['fault'])==(4,4,2,1,1)
    assert result['loaded_indices']==[1,3]
    assert result['measured_loaded_volume_m3']==pytest.approx(.12)
    assert result['physical_placed_incomplete']==1
    with pytest.raises(ValueError,match='CONFLICTING'):ledger.record(replace(rows[-1],reason='changed'))


def test_release_alone_and_unconfirmed_removal_cannot_be_success_receipts():
    with pytest.raises(ValueError,match='LOADED_REQUIRES'):
        BoxReceipt('a',1,'LOADED','r','released',physical_placed=True)
    with pytest.raises(ValueError,match='SKIPPED_REQUIRES'):
        BoxReceipt('a',1,'SKIPPED','r','requested removal',motion_terminal=True,empty_confirmed=True)
