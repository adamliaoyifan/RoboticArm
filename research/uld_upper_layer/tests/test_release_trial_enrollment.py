"""Verify the input scene and enrollment before auditing an attempt."""
from dataclasses import asdict
import json
from pathlib import Path
import shutil
import tempfile
import unittest

from release_calibration import CalibrationEnrollment, verify_enrollment
from release_scene import write_release_scene
import test_release_scene as fixtures


class EnrollmentEntryContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture=fixtures.ReleaseWorldContracts;cls.fixture.setUpClass()
        cls.temp=tempfile.TemporaryDirectory();cls.root=Path(cls.temp.name)
        f=cls.fixture
        cls.scene=cls.root/'scene'
        cls.spec=write_release_scene(f.assets,f.snapshot,f.state,f.config,f.case,f.policy,
            f.source,f.plugin,cls.scene)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup();cls.fixture.tearDownClass()

    def invoke(self,enrollment):
        path=self.root/'enrollment.json';path.write_text(json.dumps(asdict(enrollment)))
        return verify_enrollment(self.scene, path)

    def test_scene_hash_must_match_on_disk(self):
        changed = shutil.copytree(self.scene, self.root / 'changed')
        (changed / 'release.sdf').write_text('<sdf/>')
        enrollment = CalibrationEnrollment('campaign', 'workload', self.spec['case']['case_id'],
                                           1, self.spec['world_sha256'])
        path = self.root / 'changed-enrollment.json'
        path.write_text(json.dumps(asdict(enrollment)))
        with self.assertRaisesRegex(ValueError, 'RELEASE_SCENE_CHANGED'):
            verify_enrollment(changed, path)

    def test_wrong_case_or_world_rejected_before_sim_slot_or_output(self):
        for case,world in (('other',self.spec['world_sha256']),
                           (self.spec['case']['case_id'],'other')):
            with self.assertRaisesRegex(ValueError, 'CALIBRATION_ENROLLMENT_SCENE_MISMATCH'):
                self.invoke(CalibrationEnrollment('campaign','workload',case,1,world))
        self.assertFalse((self.root/'docs/status/evidence/attempt').exists())

    def test_matching_input_reaches_slot_gate_without_constructing_sim(self):
        expected = CalibrationEnrollment('campaign', 'workload', self.spec['case']['case_id'],
                                         1, self.spec['world_sha256'])
        self.assertEqual(self.invoke(expected), expected)
        self.assertFalse((self.root/'docs/status/evidence/attempt').exists())


if __name__=='__main__':unittest.main()
