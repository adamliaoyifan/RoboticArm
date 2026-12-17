"""G10 recording geometry for the standalone replay commands."""
from luggage_surface_geometry import GridSettings
from luggage_surface_geometry import extract_grid as segment
from recording import ORIGIN, STEP


def extract_grid(height_m, x, y, cfg=GridSettings()):
    return segment(height_m, x, y, cfg, cell_m=STEP, origin_xy_m=ORIGIN)
