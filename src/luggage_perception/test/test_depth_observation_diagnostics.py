"""Actual depth transactions and generated cloud callback diagnostic boundaries."""
import json

import numpy as np
import pytest
from rclpy.serialization import serialize_message

from luggage_perception.occupancy_map_store import UpdateKind, MapUpdate
from test_cargo_physical_ingress import cloud, fixture
from test_grid_depth_transaction import store, acquisition, frozen


def diagnostic(result):
    value=result.details['depth_observation']
    assert len(json.dumps(value)) < 2048
    assert set(value)=={'n_finite','n_kept','latency_sec','revision_before','revision_after',
                        'sensor_modality','sensor_frame','depth_detail'}
    assert set(value['depth_detail'])=={'rays','rays_admitted','rays_sampled','hits','free_voxels','rejected'}
    assert all(type(v) is int for v in value['depth_detail'].values())
    return value


@pytest.mark.parametrize('case',['no_points','away','structure_same_cell','hit','free_only'])
def test_actual_kernel_counts_and_refused_state_are_preserved(tmp_path,case):
    owner=store()
    kwargs={}
    if case=='no_points':kwargs['points']=np.empty((0,3))
    if case=='away':kwargs['points']=[(-.4,.005,.105)]
    if case=='structure_same_cell':
        kwargs.update(points=[(.006,.005,.105)],origin=(.005,.005,.105),
            sensor_modality='lidar',sensor_frame='lidar',stamp_key=('lidar','lidar',10**9),structure_terminal=(1,))
    if case=='free_only':kwargs['points']=[(.3,.005,.105)]
    before=frozen(owner)
    result=owner.apply_update(acquisition(owner,**kwargs))
    value=diagnostic(result);counts=value['depth_detail']
    (tmp_path/'diagnostics.json').write_text(json.dumps(value,indent=2))
    accepted=case in ('hit','free_only')
    assert result.accepted==accepted
    assert value['revision_before']==before[3].identity.revision
    assert value['revision_after']==owner.mapper.map_revision
    if accepted:
        assert owner.snapshot().acquisition_stamp_ns==10**9
        assert counts['free_voxels']>0
        assert counts['hits']==(1 if case=='hit' else 0)
        assert value['revision_after']>value['revision_before']
    else:
        assert result.reason=='VIEW_EMPTY'
        assert frozen(owner)==before
        assert counts['hits']==counts['free_voxels']==0
        assert value['revision_after']==value['revision_before']
        assert counts['rays_admitted']==(1 if case=='structure_same_cell' else 0)
        assert value['n_finite']==(0 if case=='no_points' else 1)


def test_empty_rejection_does_not_consume_operation_or_stamp():
    owner=store()
    before=frozen(owner)
    update=acquisition(owner,points=[(-.4,.005,.105)])
    for _ in range(2):
        result=owner.apply_update(update)
        assert result.reason=='VIEW_EMPTY' and diagnostic(result)['depth_detail']['rays']==0
        assert frozen(owner)==before
    # Same operation ID and acquisition stamp remain available after no mutation.
    result=owner.apply_update(acquisition(owner))
    assert result.accepted
    assert owner.snapshot().acquisition_stamp_ns==10**9
    assert owner.apply_update(acquisition(owner)).status.value=='already_processed'


@pytest.mark.parametrize('fault',['bad_origin','bad_labels','bad_frame','nonfinite_points'])
def test_pre_kernel_invalidity_has_no_invented_summary(fault):
    owner=store()
    values={}
    if fault=='bad_origin':values['origin']=(float('nan'),0.,0.)
    if fault=='bad_labels':values['structure_terminal']=(2,)
    if fault=='bad_frame':values['sensor_frame']=' '
    if fault=='nonfinite_points':values['points']=[(float('nan'),0.,0.)]
    before=frozen(owner)
    result=owner.apply_update(acquisition(owner,**values))
    assert not result.accepted and frozen(owner)==before
    if fault=='nonfinite_points':
        assert result.reason=='VIEW_EMPTY' and diagnostic(result)['n_finite']==0
    else:
        assert result.reason=='INVALID_PAYLOAD'
        assert 'depth_observation' not in result.details


def test_generated_cloud_callback_preserves_diagnostics_without_publishing_snapshot(tmp_path):
    _,owner,ingress,_,snapshots=fixture()
    ingress.lookup_rt=lambda *args:(np.eye(3),(-.3,0.,.1))
    message=cloud([(0.,0.,.3)])  # Parallel to outside X plane; misses hull.
    (tmp_path/'cloud.cdr').write_bytes(serialize_message(message))
    before=frozen(owner)
    result=ingress.receive(message,'rgbd')
    (tmp_path/'status.json').write_text(json.dumps(result,indent=2))
    assert result['reason']=='VIEW_EMPTY' and result['status']=='rejected'
    summary=result['details']['depth_observation']
    assert summary['n_finite']==1 and summary['depth_detail']['rays_admitted']==0
    assert frozen(owner)==before and not snapshots
    assert json.loads(ingress.status.messages[-1].data)==result
