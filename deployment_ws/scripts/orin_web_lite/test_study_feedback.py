"""Measured feedback streams. Stamps are nanoseconds, arrival time is monotonic seconds."""
from unittest import TestCase
from unittest.mock import Mock

from luggage_msgs.msg import DetectionFrame
from sensor_msgs.msg import JointState
from perception_web.scene import ordered_angles
from server import TOPICS, live_box
from study_feedback import StudyFeedback


def samples(stamp, angle=0., x=.1, generation=1):
    joints = JointState(name=[f'elfin_joint{i}' for i in range(1, 7)], position=[angle]+[0.]*5)
    frame = DetectionFrame(instance_id='A', generation=generation, pca_valid=True,
                           geometry_level=DetectionFrame.GEOMETRY_FULL_3D)
    joints.header.stamp.sec, joints.header.stamp.nanosec = divmod(stamp, 10**9)
    frame.header.frame_id, frame.header.stamp = 'world', joints.header.stamp
    box = frame.box
    box.header, box.height_valid, box.yaw_valid = frame.header, True, True
    box.height_source = box.HEIGHT_SOURCE_MEASURED_SUPPORT
    box.pose.position.x, box.pose.position.z = x, .21
    box.width, box.depth, box.height = .55, .32, .42
    return dict(joints=joints, detection=frame)


class FeedbackTest(TestCase):
    def setUp(self):
        self.now = 10_000_000_000
        self.node = Mock()
        self.node.count_publishers.return_value = 1
        model = Mock(names=samples(self.now)['joints'].name)
        model.state.side_effect = lambda angles: dict(angles=angles)
        self.feed = StudyFeedback(self.node, TOPICS, model, ordered_angles, live_box)

    def send(self, **messages):
        self.node.get_clock().now().nanoseconds = self.now
        for key, msg in messages.items():
            self.feed.receive(key, msg, 1.)

    def frame(self, now=None, clock=1.):
        now = now or self.now
        return self.feed.joints(now, clock)[0], self.feed.detection(now, clock)

    def test_independent_motion_and_generation(self):
        self.send(**samples(self.now))
        pose, box = self.frame()
        self.send(joints=samples(self.now+1, .05)['joints'])
        moved, same = self.frame()
        self.assertEqual(moved['angles'][0], .05)
        self.assertEqual(same, box)
        self.send(detection=samples(self.now+2, x=.15, generation=2)['detection'])
        arm, result = self.frame()
        self.assertEqual(arm, moved)
        self.assertEqual(result['generation'], 2)
        self.assertEqual(result['liveBox']['center'][0], .15)
        self.assertEqual(len(result['liveBox']['corners']), 8)

    def test_invalid_stamps_and_source_must_recover_with_new_frame(self):
        self.send(**samples(self.now))
        self.send(**samples(self.now-1))
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
        self.send(**samples(self.now+100_000_001))
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
        self.send(**samples(self.now+100_000_000))
        self.assertIn('liveBox', self.frame()[1])
        self.node.count_publishers.return_value = 2
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
        self.node.count_publishers.return_value = 1
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
        self.now += 200_000_000
        self.send(**samples(self.now))
        self.assertIsNotNone(self.frame()[0])
        self.assertIn('liveBox', self.frame()[1])

    def test_two_clocks(self):
        for by_arrival in (True, False):
            self.now += 3_000_000_000
            self.send(**samples(self.now))
            def aged(seconds):
                if by_arrival:
                    return self.frame(clock=1.+seconds)
                return self.frame(now=self.now+round(seconds*1e9))
            self.assertIsNotNone(aged(1)[0])
            self.assertIsNone(aged(1.01)[0])
            self.assertIn('liveBox', aged(2)[1])
            self.assertNotIn('liveBox', aged(2.01)[1])
            self.assertNotIn('liveBox', self.frame()[1])

    def test_invalid_geometry_no_partial_pose(self):
        for field, value in [('height_valid',False), ('height_source',3), ('yaw_valid',False)]:
            self.now += 1
            data = samples(self.now)
            setattr(data['detection'].box, field, value)
            self.send(**data)
            pose, box = self.frame()
            self.assertIsNotNone(pose)
            self.assertNotIn('liveBox', box)
            self.assertEqual(box['measured'][:2], [.55,.32])
        for field, value in [('instance_id',''), ('pca_valid',False), ('geometry_level',0)]:
            self.now += 1
            data = samples(self.now)
            setattr(data['detection'], field, value)
            self.send(**data)
            self.assertNotIn('liveBox', self.frame()[1])
        data = samples(self.now+1)
        data['detection'].header.frame_id = 'camera'
        data['joints'].name[2] = 'elfin_joint1'
        self.send(**data)
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
        data = samples(self.now+2)
        data['detection'].box.pose.orientation.w = 0.
        data['joints'].position[3] = float('nan')
        self.send(**data)
        self.assertIsNone(self.frame()[0])
        self.assertNotIn('liveBox', self.frame()[1])
