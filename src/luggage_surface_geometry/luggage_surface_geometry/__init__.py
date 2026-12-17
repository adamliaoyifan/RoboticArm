"""Geometric observations only. A fitted patch makes no statement about physical contact."""
from .grid import GridSettings, extract_grid
from .plane import PlaneFit, fit_plane
from .regions import connected_patches, contours, local_planarity

__all__ = ['GridSettings', 'PlaneFit', 'connected_patches', 'contours',
           'extract_grid', 'fit_plane', 'local_planarity']
