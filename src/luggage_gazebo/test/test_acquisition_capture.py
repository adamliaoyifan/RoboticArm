import gzip
import json

from luggage_gazebo.acquisition_capture import AcquisitionCapture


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
