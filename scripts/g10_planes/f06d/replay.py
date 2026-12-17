"""Compare every field recovered from CDR. Fast DDS leaves alignment padding unspecified."""
import json
from pathlib import Path

from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import DetectLuggage, PrepareStudy, RetainSuctionObservationV2
from rclpy.serialization import deserialize_message


def read(path, kind):
    return deserialize_message(path.read_bytes(), kind)


def verify(folder, *, corrupt=False):
    sent = read(folder/'prepare.cdr', PrepareStudy.Request)
    fresh = folder/'fresh'
    [box] = read(fresh/'detection.cdr', DetectLuggage.Response).luggage
    if corrupt:
        box.width += .001
    assert sent.detection == box, 'detection'
    assert sent.domain == read(fresh/'domain.cdr', SuctionTopDomainV2), 'domain'
    assert sent.suction == read(fresh/'retained.cdr', RetainSuctionObservationV2.Response).binding, 'suction'
    initial = read(folder/'initial/domain.cdr', SuctionTopDomainV2)
    assert sent.domain.instance_id == initial.instance_id and sent.domain.generation == initial.generation
    assert sent.domain.domain_sha256 != initial.domain_sha256
    stamp = box.header.stamp
    assert sent.evidence.initial_stamp_ns < sent.confirmed_stamp_ns < stamp.sec*10**9+stamp.nanosec
    return sent


def replay(out):
    requests = [verify(out/str(index)) for index in (1, 2)]
    assert len({r.domain.instance_id for r in requests}) == 2
    events = [json.loads(line) for line in (out/'arrival.jsonl').read_text().splitlines()]
    waits = [row['elapsed'] for row in events if row['stage'] == 'wait']
    assert len(waits) == 2 and min(waits) >= 12.
    assert sum(row['stage'] == 'submitted' for row in events) == 2
    assert events[-1]['reason'] == 'TARGET_LOST_OR_AMBIGUOUS'
    assert not (out/'3/prepare.cdr').exists()
    try:
        verify(out/'2', corrupt=True)
    except AssertionError as error:
        assert str(error) == 'detection'
    else:
        raise AssertionError('mutated width accepted')


if __name__ == '__main__':
    import sys
    replay(Path(sys.argv[1]))
