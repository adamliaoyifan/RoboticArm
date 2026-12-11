from luggage_perception.detection_window_selection import select_latest


def test_retry_reads_newest_frame_and_keeps_selected_stamp():
    rows = iter([(1., 'bad'), (2., 'good')])
    waits = []
    result = select_latest(latest=lambda: next(rows),
        evaluate=lambda frame, stamp: (frame if frame == 'good' else None, .8, 'retry'),
        wait_newer=lambda stamp, period: waits.append((stamp, period)),
        retryable=lambda reason: True, retries=2, period=.1)
    assert (result.detected, result.stamp, result.attempt) == ('good', 2., 1)
    assert waits == [(1., .1)]


def test_terminal_refusal_does_not_retry_or_fall_back():
    waits = []
    result = select_latest(latest=lambda: (3., 'ambiguous'),
        evaluate=lambda frame, stamp: (None, .4, 'ambiguous'),
        wait_newer=lambda *args: waits.append(args), retryable=lambda reason: False,
        retries=3, period=.1)
    assert result.detected is None and result.reason == 'ambiguous'
    assert result.stamp == 3. and waits == []


def test_empty_window_has_bounded_retries():
    waits = []
    result = select_latest(latest=lambda: None, evaluate=lambda *args: None,
        wait_newer=lambda *args: waits.append(args), retryable=lambda reason: True,
        retries=2, period=.1)
    assert result.reason == 'DETECT_NO_CLOUD' and result.stamp is None
    assert len(waits) == 2
