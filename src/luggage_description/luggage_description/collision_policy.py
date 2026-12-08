"""Shared geometric contact policy; not a force/compliance permission."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import math

PENETRATION_TOLERANCE_M = float((Path(get_package_share_directory('luggage_description')) /
    'config/collision_penetration_tolerance_m.txt').read_text().strip())
if not math.isfinite(PENETRATION_TOLERANCE_M) or PENETRATION_TOLERANCE_M < 0:
    raise ValueError('INVALID_COLLISION_PENETRATION_TOLERANCE')

def contact_allowed(depth_m):
    return math.isfinite(depth_m) and 0 <= depth_m <= PENETRATION_TOLERANCE_M
