import numpy as np
import pytest

from operational_coverage import ARM, TOOL, PAYLOAD, coverage, mark, ORIGIN, PITCH


def grid(*codes):
    bits = np.array(codes, dtype=np.uint8).reshape(1, 1, 1, -1)
    active = np.ones(bits.shape[1:], bool)
    states = np.ones(active.shape, np.uint8)
    sources = states.copy()
    return bits, active, states, sources, ~active


def test_masks_use_unions_and_clear_payload_after_release():
    bits, *volume = grid(ARM, TOOL, TOOL | PAYLOAD, PAYLOAD, 0)
    result = coverage(np.repeat(bits, 2, axis=0), *volume)
    assert result['union']['loaded']['cells'] == 4
    assert result['union']['unloaded']['cells'] == 3
    assert result['union']['payload']['cells'] == 2
    assert result['full_route'] is None


def test_unknown_does_not_shrink_denominator():
    bits, active, states, sources, blocked = grid(ARM, TOOL, PAYLOAD, PAYLOAD)
    states.flat[0], sources.flat[0], blocked.flat[0] = 0, 0, True
    sources.flat[1] = 4
    states.flat[2], sources.flat[2], blocked.flat[2] = 2, 3, True
    result = coverage(bits, active, states, sources, blocked)
    assert result['observed_fraction'] == .25
    assert result['usable_fraction'] == .5
    assert result['union']['loaded']['structure'] == 1
    assert result['union']['loaded']['verified'] == 1
    assert result['union']['loaded']['unknown'] == 1


def test_no_sample_or_only_inactive_cells_is_missing():
    bits, active, states, sources, blocked = grid(ARM, 0)
    active.flat[0] = False
    result = coverage(bits, active, states, sources, blocked)
    assert result['observed_fraction'] is None
    assert result['usable_fraction'] is None


@pytest.mark.parametrize('bad', ['states', 'shape', 'unblocked', 'structure', 'bits'])
def test_reject_incoherent_volume(bad):
    bits, active, states, sources, blocked = grid(ARM, TOOL)
    if bad == 'states':
        states.flat[0] = 9
    if bad == 'shape':
        active = active[:, :, :1]
    if bad == 'unblocked':
        states.flat[0] = 0
    if bad == 'structure':
        sources.flat[0] = 3
    if bad == 'bits':
        bits.flat[0] = 8
    with pytest.raises(ValueError, match='INCONSISTENT_GRID'):
        coverage(bits, active, states, sources, blocked)


def test_container_coordinates_are_not_wrapped_or_transposed():
    bits = np.zeros((3, 2, 4), np.uint8)
    mark(bits, ORIGIN + PITCH * np.array([[3.5, 1.5, 2.5], [-.1, .5, .5], [0, 0, 3.1]]), ARM)
    assert np.argwhere(bits).tolist() == [[2, 1, 3]]


def test_receipt_rejects_mixed_maps_and_substituted_layout(tmp_path):
    from operational_coverage import verify_inputs, digest
    layout = tmp_path/'layout'
    layout.write_text('first')
    identity = dict(source=dict(content_sha256='a'), operation=dict(request_id='r'))
    receipt = dict(map_sha256='a', request_id='r', sha256=dict(layout=digest(layout)))
    verify_inputs(receipt, identity, dict(layout=layout))
    with pytest.raises(ValueError, match='SCAN_INPUT_MISMATCH'):
        verify_inputs(dict(receipt, map_sha256='b'), identity, dict(layout=layout))
    layout.write_text('second')
    with pytest.raises(ValueError, match='SCAN_INPUT_MISMATCH'):
        verify_inputs(receipt, identity, dict(layout=layout))


def test_supported_count_requires_consecutive_successful_branches():
    from operational_coverage import capacities
    layout = dict(layers=[dict(with_robot=0, layout=[]) for _ in range(6)], total=0)
    assert capacities(layout, '') == ([0]*4, 0)
    for trace in ('blocked 0', 'ok 1 0 0 0 0 0 0.01' + ' 0'*12, 'ok 0 0 0 0 0 0 .01 nan' + ' 0'*11):
        with pytest.raises(ValueError, match='INCOMPLETE_LAYOUT_OR_TRACE'):
            capacities(layout, trace)
    layout['layers'][1]['with_robot'] = 4
    with pytest.raises(ValueError, match='INVALID_STATIC_LAYER'):
        capacities(layout, '')
