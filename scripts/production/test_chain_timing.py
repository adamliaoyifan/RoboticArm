import pytest

from chain_timing import measure


def example():
    arrival = dict(generation=3, model_name='carryon_1_3')
    cycle = dict(index=2, prefix='box2_', pickup_identity=dict(
        expected_generation=3, model_name=arrival['model_name']),
        begin=1., end=502., placed=True, status='complete')
    frame = dict(arrival=arrival, epoch=1, exposure_ns=10000000, seq=1, published_ns=2_000_000_000)
    stages = [dict(stage='box2_prepare', begin=1.25, elapsed_s=4., outcome='pass')]

    def event(seq, name, before, after, wall):
        switch = dict(operation=name, seq=seq, sim_ns=seq * 10000000, epoch=1, arrival=arrival)
        return dict(before_mask=before, mask=after, switch=switch, seq=seq, gate='ok',
                    start_ns=wall * 10**9 - 1000, end_ns=wall * 10**9)

    return cycle, frame, [event(2, 'attach', 'empty', 'held', 7),
                          event(3, 'release', 'held', 'empty', 500)], stages


def test_slow_process_keeps_clock_domains_and_nested_intervals_separate():
    result = measure(*example())
    assert result['rgbd_publish_to_release_wall_s'] == 498.
    assert result['exposure_to_release_sim_s'] == .02
    assert result['cycle_wall_s'] == 501.
    assert result['prepare_wall_s'] == 4.


@pytest.mark.parametrize('failure', ['missing', 'duplicate', 'event', 'clock', 'epoch', 'box', 'cycle'])
def test_incomplete_cycles_cannot_supply_a_placement_time(failure):
    cycle, frame, events, stages = example()
    if failure == 'missing':
        events.pop()
    if failure == 'duplicate':
        stages.append(stages[0])
    if failure == 'event':
        events[1]['switch']['operation'] = 'attach'
    if failure == 'clock':
        events[1]['end_ns'] = 0
    if failure == 'epoch':
        events[1]['switch']['epoch'] = 2
    if failure == 'box':
        cycle['pickup_identity']['expected_generation'] = 1
    if failure == 'cycle':
        cycle['placed'] = False
    with pytest.raises(ValueError):
        measure(cycle, frame, events, stages)


def test_sim_pickup_uses_step_clock_without_claiming_an_rgbd_detection():
    cycle, frame, events, stages = example()
    result = measure(cycle, dict(frame, domain='abc', size=[.55,.4,.25]), events, stages)
    assert result['truth_state_to_release_wall_s'] == 498.
    assert result['truth_state_to_cycle_end_wall_s'] == 500.
    assert result['truth_state_to_release_sim_s'] == .02
    assert 'rgbd_publish_to_release_wall_s' not in result
