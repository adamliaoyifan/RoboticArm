"""Count decoded RTPS traffic from one passive capture, without subscribing."""
from collections import Counter


def measure(capture, packets):
    """Windows are disjoint and half-open. Every fragment has one byte charge."""
    windows = []
    previous = capture['start_ns']
    for spec in capture['windows']:
        if not previous <= spec['start_ns'] < spec['end_ns'] <= capture['end_ns']:
            raise ValueError('capture windows must be ordered, disjoint and inside the capture')
        previous = spec['end_ns']
        windows.append(dict(window=spec, discovery_bytes=0, control_bytes=0,
                            data_bytes=0, retransmitted_bytes=0, unassigned_bytes=0, writers={}))
    missing = []
    if not windows or capture.get('complete') is not True or capture.get('dropped_packets') != 0:
        missing.append('incomplete_capture')
    fragments = set()
    samples = set()
    index = 0
    previous = capture['start_ns']
    for packet in packets:
        stamp = packet['stamp_ns']
        size = packet['bytes']
        if (type(stamp) is not int or not previous <= stamp < capture['end_ns']
                or type(size) is not int or size <= 0):
            raise ValueError('invalid packet timestamp, order or size')
        previous = stamp
        while index < len(windows) and stamp >= windows[index]['window']['end_ns']:
            index += 1
            samples.clear()
        if index == len(windows):
            continue
        window = windows[index]
        kind = packet['kind']
        within = stamp >= window['window']['start_ns']
        if kind in ('DISCOVERY', 'CONTROL'):
            if within:
                window[kind.lower() + '_bytes'] += size
            continue
        writer = packet.get('writer_guid')
        topic = capture['writers'].get(writer)
        sequence = packet.get('sequence')
        fragment = packet.get('fragment') if kind == 'DATA_FRAG' else 0
        minimum_fragment = 1 if kind == 'DATA_FRAG' else 0
        if (kind not in ('DATA', 'DATA_FRAG') or not topic or type(sequence) is not int
                or sequence <= 0 or type(fragment) is not int or fragment < minimum_fragment):
            if within:
                window['unassigned_bytes'] += size
            continue
        key = writer, sequence, fragment
        repeated = key in fragments or packet.get('retransmission', False)
        fragments.add(key)
        if not within:
            continue
        totals = window['writers'].setdefault(writer, dict(topic=topic, samples=0,
            data_bytes=0, retransmitted_bytes=0, submessages=Counter()))
        totals['submessages'][kind] += 1
        field = 'retransmitted_bytes' if repeated else 'data_bytes'
        window[field] += size
        totals[field] += size
        sample = writer, sequence
        if not repeated and sample not in samples:
            totals['samples'] += 1
            samples.add(sample)
    for window in windows:
        spec = window['window']
        if window['unassigned_bytes']:
            missing.append('unassigned_bytes:' + spec['name'])
        control = spec.get('positive_control_topic')
        if control and not any(row['topic'] == control and row['samples']
                               for row in window['writers'].values()):
            missing.append('missing_positive_control:' + spec['name'])
        window['data_MB_s'] = window['data_bytes'] * 1000 / (spec['end_ns'] - spec['start_ns'])
    return dict(status='not_evaluated' if missing else 'complete',
                link=capture['link'], missing=missing, windows=windows)
