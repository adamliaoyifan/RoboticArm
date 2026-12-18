"""Newton bridge and isolated physical worker support."""
from pathlib import Path
import sys


def _prefer_installed_bundle():
    bundle = Path(__file__).resolve().parent / "_bundle"
    if bundle.is_dir():
        sys.path.insert(0, str(bundle))


_prefer_installed_bundle()
