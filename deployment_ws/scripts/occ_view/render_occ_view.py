#!/usr/bin/env python3
"""Render one archived occupancy snapshot. Headless, read-only, no ROS."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from occ_view import main

if __name__ == "__main__":
    raise SystemExit(main())
