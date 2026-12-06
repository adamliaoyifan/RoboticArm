from copy import deepcopy
import numpy as np
import pytest
from sensor_msgs.msg import JointState
from test_container_depth_observer import pair
from luggage_perception.observer_depth import SettledDepthRays
from luggage_perception.ros_message_adapters import cloud_points_from_msg


def rays(*, moving=False):
    output = SettledDepthRays(stride=1)
    image, info = pair()
    output.store('image',image);output.store('info',info)
    for stamp in np.linspace(.1,1.,10):
        joints = JointState(name=['elfin_joint%d'%i for i in range(1,7)],
                            position=[float(stamp) if moving else 0.]*6,velocity=[0.]*6)
        joints.header.stamp.sec=int(stamp)
        joints.header.stamp.nanosec=round((stamp-int(stamp))*1e9)
        output.joints(joints)
    return output


def test_optical_rays_keep_all_observed_points_and_original_acquisition():
    output = rays();cloud,reason = output.next_cloud(1.)
    assert reason=='OBSERVED_OPTICAL_RAYS'
    assert cloud.header==output.images[10**9].header
    np.testing.assert_allclose(cloud_points_from_msg(cloud),[[0,0,1],[0,1,2],[.5,.5,1]])
    assert output.next_cloud(1.)[0] is None


@pytest.mark.parametrize('moving,now',[(True,1.),(False,3.),(False,.5)])
def test_moving_stale_future_views_publish_nothing(moving,now):
    assert rays(moving=moving).next_cloud(now)[0] is None


def test_missing_stamp_pair_does_not_use_nearest_intrinsics():
    output = rays(); info=output.infos.pop(10**9)
    info.header.stamp.nanosec=1;output.store('info',info)
    assert output.next_cloud(1.)[0] is None


def test_bad_frame_refuses_without_consuming_stamp():
    output = rays();output.infos[10**9]=deepcopy(output.infos[10**9])
    output.infos[10**9].header.frame_id='other'
    with pytest.raises(ValueError,match='FRAME_MISMATCH'):output.next_cloud(1.)
    assert output.last_stamp==0


def test_bounded_latest_input_storage():
    output = rays()
    for stamp in range(2,20):
        image,info=pair();image.header.stamp.sec=stamp;info.header.stamp.sec=stamp
        output.store('image',image);output.store('info',info)
    assert len(output.images)==len(output.infos)==8


def test_conversion_does_not_grant_motion_admission():
    output = rays(moving=True)
    cloud, reason = output.convert_next(1.)
    assert cloud is not None and reason == 'OBSERVED_OPTICAL_RAYS'
    assert output.admit(cloud, 1.) == (None, 'ROBOT_NOT_SETTLED')
    assert output.counters['converted'] == output.counters['motion_refused'] == 1
    assert output.convert_next(1.)[0] is None


@pytest.mark.parametrize('first', ['image', 'info'])
def test_fifteen_hz_pairs_complete_in_either_arrival_order_without_polling(first):
    output = rays()
    assert output.next_cloud(1.)[0] is not None
    stamps = []
    for index in range(1, 46):
        image, info = pair()
        stamp = 10**9 + round(index*10**9/15)
        for message in (image, info):
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
        messages = {'image': image, 'info': info}
        output.store(first, messages[first])
        assert output.convert_next(stamp/1e9)[0] is None
        second = 'info' if first == 'image' else 'image'
        output.store(second, messages[second])
        cloud, _ = output.convert_next(stamp/1e9)
        assert cloud is not None
        stamps.append(cloud.header.stamp.sec*10**9+cloud.header.stamp.nanosec)
        assert output.convert_next(stamp/1e9)[0] is None
    assert len(set(stamps)) == 45
    assert output.counters['overflow'] <= 2*46


def fifteen_hz_admissions(max_rate_hz, *, count=8):
    output = SettledDepthRays(stride=1, max_rate_hz=max_rate_hz)
    admitted, reasons = [], []
    still = JointState(name=['elfin_joint%d'%i for i in range(1,7)],position=[0.]*6,velocity=[0.]*6)
    for stamp in np.linspace(.1,1.,10):
        still.header.stamp.sec=int(stamp)
        still.header.stamp.nanosec=round((stamp-int(stamp))*1e9)
        output.joints(still)
    for index in range(count):
        stamp = round((1.+index/15)*10**9)
        image, info = pair()
        for message in (image, info):
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
        output.store('image',image);output.store('info',info)
        still.header.stamp.sec,still.header.stamp.nanosec = divmod(stamp, 10**9)
        output.joints(still)
        cloud, reason = output.next_cloud(stamp/1e9)
        reasons.append(reason)
        if cloud is not None: admitted.append(cloud.header.stamp.sec*10**9+cloud.header.stamp.nanosec)
    return output, admitted, reasons


def test_rate_limit_keeps_one_frame_per_acquisition_window():
    output, admitted, reasons = fifteen_hz_admissions(10.)
    assert admitted == [round((1.+index/15)*10**9) for index in (0, 2, 3, 5, 6)]
    assert reasons.count('DEPTH_PACED_OUT') == output.counters['paced_out'] == 3
    assert output.counters['motion_refused'] == 0


def test_without_rate_limit_every_settled_frame_is_admitted():
    output, admitted, reasons = fifteen_hz_admissions(0.)
    assert len(admitted) == 8 and set(reasons) == {'OBSERVED_OPTICAL_RAYS'}
    assert output.counters['paced_out'] == 0


def test_motion_refused_frames_do_not_claim_a_rate_window():
    output = SettledDepthRays(stride=1, max_rate_hz=10.)
    output.gate.accepts_cloud = lambda stamp, now: stamp >= 1.05
    for sec in (1., 1.05):
        image, info = pair()
        for message in (image, info): message.header.stamp.sec = int(sec)
        image.header.stamp.nanosec = info.header.stamp.nanosec = round((sec-int(sec))*10**9)
        output.store('image',image);output.store('info',info)
        cloud, reason = output.next_cloud(sec)
        assert (cloud is None) == (sec == 1.) and reason == ('ROBOT_NOT_SETTLED' if sec == 1. else 'OBSERVED_OPTICAL_RAYS')
    assert (output.counters['motion_refused'], output.counters['paced_out']) == (1, 0)


def test_negative_or_undefined_rate_refuses():
    for rate in (-1., float('nan'), float('inf')):
        with pytest.raises(ValueError): SettledDepthRays(stride=1, max_rate_hz=rate)
