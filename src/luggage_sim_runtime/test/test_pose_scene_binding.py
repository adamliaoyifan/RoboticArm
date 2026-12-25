"""The rehearsal pose file must already cite the launched scene revision."""

import os
from pathlib import Path
import unittest

from luggage_sim_runtime.startup_probe import cell_binding


ARCHIVE = os.getenv('ELFIN_ST09_ARCHIVED_PREFIX')
DEFAULT = Path(__file__).resolve().parents[3] / 'install-st09'


@unittest.skipUnless(ARCHIVE or DEFAULT.is_dir(), 'archived ST09 cell installation unavailable')
class PoseSceneBinding(unittest.TestCase):
    def test_installed_sim_deploy_pair_is_bound(self):
        binding = cell_binding(ARCHIVE or DEFAULT)
        self.assertTrue(binding["bound"], binding)
        self.assertEqual(
            binding["pose_file_revision"], binding["scene_file_revision"])
        self.assertEqual(binding["pose_name"], "pickup_observe_sim")
        self.assertTrue(all(
            value == binding["scene_file_revision"]
            for value in binding["capture_revisions"].values()))


if __name__ == "__main__":
    unittest.main()
