import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from luggage_msgs.msg import DetectionFrame
from plan_layer import read_review
from server import Dashboard


class BoxLayerTests(unittest.TestCase):
    def test_partial_and_expired_measurement(self):
        dashboard = Dashboard(Mock(), None)
        frame = DetectionFrame(pca_valid=True)
        frame.box.width, frame.box.depth, frame.box.height = .5, .3, .2
        dashboard.receive('detection', frame)
        self.assertEqual(dashboard.status()['measured'], [.5, .3, None])
        frame.box.height_valid = True
        self.assertEqual(dashboard.status()['measured'], [.5, .3, .2])
        dashboard.arrivals['detection'][-1] -= 3
        self.assertNotIn('measured', dashboard.status())

    def test_live_box_without_review(self):
        dashboard = Dashboard(Mock(), None)
        frame = DetectionFrame(pca_valid=True)
        frame.header.frame_id = frame.box.header.frame_id = 'world'
        frame.box.width, frame.box.depth, frame.box.height = .6, .4, .2
        frame.box.pose.position.y = 1.2
        frame.box.pose.orientation.z = frame.box.pose.orientation.w = .5**.5
        dashboard.receive('detection', frame)
        self.assertNotIn('liveBox', dashboard.status())
        frame.box.height_valid = True
        live = dashboard.status()['liveBox']
        self.assertEqual(live['center'], [0., 1.2, 0.])
        self.assertEqual(len(live['corners']), 8)
        for v, expected in zip(live['corners'][0], [.2, .9, -.1]):
            self.assertAlmostEqual(v, expected)
        frame.header.frame_id = 'camera'
        self.assertNotIn('liveBox', dashboard.status())
        frame.header.frame_id = 'world'
        dashboard.arrivals['detection'][-1] -= 3
        self.assertNotIn('liveBox', dashboard.status())

    def test_new_attempt_clears_old_box(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            old = root/'g10-box2-review-20261214-200000-000000'
            old.mkdir()
            plan = dict(target=[1,2,3], pick=[1,2,4], settled=[0,1,2],
                        measured=[.5,.4,.3], bound=[.6,.5,.4])
            for key in ('sourceCorners', 'boundCorners', 'destinationCorners'):
                plan[key] = [[0,0,0]]*8
            path = old/'box-view.json'
            path.write_text(json.dumps(dict(plan=plan, scene='site', box='A', static=True, revision=1)))
            self.assertEqual(read_review(root, 'site')['plan'], plan)
            self.assertNotIn('plan', read_review(root, 'other'))
            (root/'g10-box1-review-20261215-100000-000000').mkdir()
            self.assertNotIn('plan', read_review(root, 'site'))
            self.assertEqual(read_review(root, 'site', old)['plan'], plan)
            (old/'stopped.json').write_text('{"reason":"cancel"}')
            self.assertNotIn('plan', read_review(root, 'site', old))
