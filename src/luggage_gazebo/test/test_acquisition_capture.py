import gzip
import json
import pytest

from luggage_sim_runtime.acquisition_capture import AcquisitionCapture, RGB_TOPIC


def test_selected_acquisition_keeps_original_bytes_and_history(tmp_path):
    capture=AcquisitionCapture()
    capture.add('/depth','Image',10,b'previous')
    capture.add('/depth','Image',20,b'exact-depth')
    capture.add('/mask','Image',20,b'exact-mask')
    result=capture.write(tmp_path/'case',20,required_topics=('/depth','/mask'))
    assert result['selected_acquisition_complete']
    assert len(result['records'])==3
    row=result['records'][1]
    assert row['acquisition_stamp_ns']==20
    assert gzip.decompress((tmp_path/'case'/row['file']).read_bytes())==b'exact-depth'
    assert json.loads((tmp_path/'case/manifest.json').read_text())==result


def test_later_image_never_substitutes_missing_selected_frame(tmp_path):
    capture=AcquisitionCapture()
    capture.add('/depth','Image',21,b'later')
    capture.add('/mask','Image',20,b'mask')
    result=capture.write(tmp_path/'case',20,required_topics=('/depth','/mask'))
    assert not result['selected_acquisition_complete']
    assert result['missing_at_acquisition']==['/depth']
    assert all(row['topic']!='/depth' for row in result['records'])


def test_memory_eviction_reports_missing_instead_of_inventing_frame(tmp_path):
    capture=AcquisitionCapture(memory_limit=5)
    capture.add('/depth','Image',20,b'1234')
    capture.add('/mask','Image',20,b'5678')
    result=capture.write(tmp_path/'case',20,required_topics=('/depth','/mask'))
    assert result['missing_at_acquisition']==['/depth']
    assert capture.bytes<=5


def test_freeze_and_late_exact_callback_are_distinct_without_substitution(tmp_path):
    now = [100]
    capture = AcquisitionCapture(clock_ns=lambda: now[0])
    capture.add('/color', 'Image', 19, b'previous')
    capture.add('/depth', 'Image', 20, b'exact-depth')
    result = capture.write(tmp_path/'selected', 20, required_topics=('/color', '/depth'))
    assert not result['selected_acquisition_complete']
    assert result['capture_diagnostics']['frozen_sequence'] == 2
    now[0] = 150
    capture.record_late_arrival('/color', 21)  # Wrong stamp is not a late exact input.
    assert not (tmp_path/'selected/post_freeze.jsonl').exists()
    capture.record_late_arrival('/color', 20)
    capture.record_late_arrival('/color', 20)  # One event per missing exact key.
    events = (tmp_path/'selected/post_freeze.jsonl').read_text().splitlines()
    assert len(events) == 1
    event = json.loads(events[0])
    assert event['received_monotonic_ns'] > event['frozen_monotonic_ns']
    assert event['reason'] == 'EXACT_CALLBACK_AFTER_FREEZE' and not event['raw_exported']
    assert not json.loads((tmp_path/'selected/manifest.json').read_text())['selected_acquisition_complete']


def test_memory_and_time_eviction_have_separate_bounded_diagnostics(tmp_path):
    capture = AcquisitionCapture(memory_limit=5, retention_ns=5)
    capture.add('/color', 'Image', 10, b'1234')
    capture.add('/depth', 'Image', 10, b'5678')
    capture.add('/mask', 'Image', 20, b'x')
    result = capture.write(tmp_path/'selected', 20, required_topics=('/mask', '/color'))
    topics = result['capture_diagnostics']['topics']
    assert topics['/color']['evicted_memory'] == 1
    assert topics['/depth']['evicted_time'] == 1
    assert result['missing_at_acquisition'] == ['/color']
    for stamp in range(21, 200):
        capture.add('/mask', 'Image', stamp, b'12345')
    result = capture.write(tmp_path/'bounded', 199, required_topics=('/mask',))
    assert len(result['capture_diagnostics']['recent_evictions']) == 64


@pytest.mark.parametrize('offset,complete', [
    (0, True), (-67_000_000, True), (67_000_000, True),
    (-67_000_001, False), (67_000_001, False)])
def test_rgb_context_uses_inclusive_rounded_15hz_period_only(tmp_path, offset, complete):
    capture = AcquisitionCapture()
    stamp = 1_000_000_000
    capture.add(RGB_TOPIC, 'Image', stamp+offset, b'original-color')
    capture.add('/depth', 'Image', stamp, b'exact-depth')
    result = capture.write(tmp_path/'case', stamp, required_topics=(RGB_TOPIC, '/depth'))
    assert result['selected_acquisition_complete'] == complete
    assert result['missing_at_acquisition'] == ([] if offset == 0 else [RGB_TOPIC])
    if complete:
        association = result['rgb_association']
        assert association['offset_ns'] == offset
        assert association['rgb_stamp_ns'] == stamp+offset
        assert gzip.decompress((tmp_path/'case'/association['file']).read_bytes()) == b'original-color'
    else:
        assert result['missing_required_inputs'] == [RGB_TOPIC]


@pytest.mark.parametrize('offsets,chosen', [
    ([-50_000_000, 20_000_000], 20_000_000),
    ([-20_000_000, 20_000_000], -20_000_000),
    ([-20_000_000, 0, 20_000_000], 0)])
def test_rgb_nearest_tie_and_exact_preference(tmp_path, offsets, chosen):
    capture = AcquisitionCapture()
    for offset in offsets:
        capture.add(RGB_TOPIC, 'Image', 1_000_000_000+offset, str(offset).encode())
    result = capture.write(tmp_path/'case', 1_000_000_000, required_topics=(RGB_TOPIC,))
    assert result['rgb_association']['offset_ns'] == chosen


def test_duplicate_rgb_at_chosen_stamp_is_ambiguous(tmp_path):
    capture = AcquisitionCapture()
    for raw in (b'first', b'conflict'):
        capture.add(RGB_TOPIC, 'Image', 1_000_000_000, raw)
    with pytest.raises(ValueError, match='SELECTED_RGB_NOT_UNIQUE'):
        capture.write(tmp_path/'case', 1_000_000_000, required_topics=(RGB_TOPIC,))


def test_nearby_rgb_does_not_relax_exact_depth_and_late_rgb_cannot_upgrade_freeze(tmp_path):
    capture = AcquisitionCapture()
    capture.add(RGB_TOPIC, 'Image', 933_000_000, b'context')
    capture.add('/depth', 'Image', 999_000_000, b'nearby-depth')
    result = capture.write(tmp_path/'case', 1_000_000_000, required_topics=(RGB_TOPIC, '/depth'))
    assert result['missing_required_inputs'] == ['/depth']
    frozen = (tmp_path/'case/manifest.json').read_bytes()
    capture.add(RGB_TOPIC, 'Image', 1_000_000_000, b'exact-later')
    assert (tmp_path/'case/manifest.json').read_bytes() == frozen


def test_missing_rgb_keeps_full_retained_stamp_inventory(tmp_path):
    capture = AcquisitionCapture()
    stamp = 2_000_000_000
    for offset in (-131_000_000, 131_000_000):
        capture.add(RGB_TOPIC, 'Image', stamp+offset, b'context')
    result = capture.write(tmp_path/'case', stamp, required_topics=(RGB_TOPIC,))
    assert not result['selected_acquisition_complete']
    assert result['capture_diagnostics']['retained_rgb_stamps_ns'] == [
        stamp-131_000_000, stamp+131_000_000]
    assert result['rgb_association'] is None
