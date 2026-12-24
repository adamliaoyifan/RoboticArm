"""Visual identity and size tier have separate failure modes."""
from pathlib import Path
import unittest


_MODELS = Path(__file__).resolve().parents[1] / "models"


class TestCacheTierSeparation(unittest.TestCase):
    def test_unknown_visual_rejected_independently_of_tier(self):
        """Finding 2: unknown visual ids must be rejected before path
        normalization (no silent loafbrr fallback), even with a valid
        catalog tier."""
        from luggage_description.suitcase_visual import (
            MeshReferenceError, resolve_observable_reference)
        with self.assertRaises(MeshReferenceError) as ctx:
            resolve_observable_reference(
                _MODELS, (0.55, 0.40, 0.25), "unknown_visual")
        self.assertIn("unknown visual id", str(ctx.exception))
        self.assertNotIn("unknown size tier", str(ctx.exception))
        with self.assertRaises(MeshReferenceError) as ctx2:
            resolve_observable_reference(
                _MODELS, (0.61, 0.44, 0.27), "suitcase_loafbrr")
        self.assertIn("unknown size tier", str(ctx2.exception))
