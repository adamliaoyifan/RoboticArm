import json

import pytest

from observation_snapshots import ObservationSnapshots


def journal(run, stages):
    (run/'driver').mkdir(exist_ok=True)
    (run/'driver/manifest.json').write_text(json.dumps(dict(stages=stages)))


def test_only_completed_authorized_initial_views_trigger_once(tmp_path):
    calls = []
    journal(tmp_path, [dict(stage='observe_uld_aperture_aim', outcome='running'),
                       dict(stage='return_pick_box2', outcome='pass')])
    collector = ObservationSnapshots(tmp_path, lambda: calls.append(1) or dict(success=True))
    collector.poll()
    assert calls == []
    journal(tmp_path, [dict(stage='observe_uld_aperture_aim', outcome='pass', begin=1., elapsed_s=2.),
                       dict(stage='return_pick_observe', outcome='pass'),
                       dict(stage='box2_return_pick_observe', outcome='pass')])
    collector.poll()
    collector.poll()
    result = collector.finish()
    assert len(calls) == 2 and result['complete']
    assert [r['stage'] for r in result['receipts']] == ['observe_uld_aperture_aim', 'return_pick_observe']


@pytest.mark.parametrize('failure', ['timeout', 'negative'])
def test_failed_snapshot_is_durable_and_never_resent(tmp_path, failure):
    journal(tmp_path, [dict(stage='observe_uld_aperture_aim', outcome='pass')])
    calls = []
    def flush():
        state = json.loads((tmp_path/'observation_snapshots.json').read_text())
        assert state['receipts'][0]['reason'] == 'SNAPSHOT_PENDING'
        calls.append(1)
        if failure == 'timeout':
            raise TimeoutError('reply unknown')
        return dict(success=False, reason='controlled refusal')
    collector = ObservationSnapshots(tmp_path, flush)
    collector.poll()
    result = collector.finish()
    assert calls == [1] and not result['complete']
    assert result['errors'] == ['INITIAL_OBSERVATION_SNAPSHOT_FAILED:observe_uld_aperture_aim']


def test_snapshot_cardinality_bound_never_increases_product_actions(tmp_path):
    journal(tmp_path, [dict(stage='observe_'+str(i), outcome='pass') for i in range(7)])
    calls = []
    collector = ObservationSnapshots(tmp_path, lambda: calls.append(1) or dict(success=True))
    result = collector.finish()
    assert len(calls) == 4
    assert not result['complete'] and result['errors'] == ['INITIAL_OBSERVATION_SNAPSHOT_LIMIT']


def test_incomplete_or_refused_view_never_manufactures_capture(tmp_path):
    collector = ObservationSnapshots(tmp_path, lambda: pytest.fail('unexpected RPC'))
    collector.poll()
    journal(tmp_path, [dict(stage='observe_uld_aperture_aim', outcome='refused')])
    result = collector.finish()
    assert result['receipts'] == [] and result['journal_read_errors'] == 1
