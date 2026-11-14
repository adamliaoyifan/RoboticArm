"""Real owner write ordering: declaration is not a race with the first cloud."""
import threading

import pytest
from luggage_perception.occupancy_map_store import OccupancyMapStore, MapUpdate, UpdateKind
from test_grid_depth_transaction import mapper, acquisition, frozen
from test_cargo_empty_initialization import declaration


@pytest.mark.parametrize('kind',[UpdateKind.INTEGRATE_VIEW,UpdateKind.INTEGRATE_DEPTH_VIEW])
def test_pending_declaration_refuses_without_consuming_observation(kind):
    owner=OccupancyMapStore(mapper(),clock_ns=lambda:10**9,require_initial_declaration=True)
    update=acquisition(owner)
    from dataclasses import replace
    update=replace(update,kind=kind)
    before=frozen(owner)
    assert owner.apply_update(update).reason=='WAIT_INITIAL_EMPTY_DECLARATION'
    assert frozen(owner)==before and not owner._integrated and not owner._processed
    assert owner.apply_update(declaration(owner)).accepted
    assert owner.apply_update(update).accepted
    assert owner.snapshot().acquisition_stamp_ns==10**9
    assert owner.apply_update(MapUpdate('reset',UpdateKind.RESET)).accepted
    assert owner.snapshot().initialization_id==''
    assert owner.apply_update(acquisition(owner,1)).accepted
    assert owner.lifecycle.state=='VALID' and owner.snapshot().initialization_id==''


def test_immediate_mode_and_configuration_identity():
    a=OccupancyMapStore(mapper(),clock_ns=lambda:10**9)
    b=OccupancyMapStore(mapper(),clock_ns=lambda:10**9,require_initial_declaration=True)
    assert a.lifecycle.record.config_digest!=b.lifecycle.record.config_digest
    assert a.apply_update(acquisition(a)).accepted
    assert b.apply_update(acquisition(b)).reason=='WAIT_INITIAL_EMPTY_DECLARATION'


def test_queued_predeclaration_acquisition_cannot_cross_rotated_epoch():
    owner=OccupancyMapStore(mapper(),clock_ns=lambda:10**9,require_initial_declaration=True)
    original=owner._txn_lock;entered=threading.Event();main=threading.get_ident()
    class ObservedLock:
        def __enter__(self):
            if threading.get_ident()!=main:entered.set()
            original.acquire()
        def __exit__(self,*_):original.release()
    owner._txn_lock=ObservedLock()
    outcomes=[]
    with owner._txn_lock:
        worker=threading.Thread(target=lambda:outcomes.append(owner.apply_update(acquisition(owner))))
        worker.start()
        assert entered.wait(2.),'worker did not reach transaction boundary'
        assert owner.apply_update(declaration(owner)).accepted
    worker.join(2.)
    assert not worker.is_alive()
    assert len(outcomes)==1 and outcomes[0].reason=='EPOCH_MISMATCH_UNDER_RACE'
    assert owner.snapshot().acquisition_stamp_ns==0
    assert owner.apply_update(acquisition(owner,1)).accepted
