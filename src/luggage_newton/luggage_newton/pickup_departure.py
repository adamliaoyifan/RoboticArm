"""Ordered pickup departure of the physical cargo hull in container_link."""
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from research.newton_scene.pickup_support import mesh_vertices


class PickupDeparture:
    epsilon = 1e-7

    @classmethod
    def load(cls, folder, hello, cargo):
        pin, = (digest for path, digest in hello['loaded'].items() if Path(path).name == 'pickup_platform.stl')
        return cls(cargo, mesh_vertices(folder/'pickup_platform.stl', pin))

    def __init__(self, cargo, deck):
        vertices = np.unique(cargo, axis=0)
        self.vertices = vertices[ConvexHull(vertices).vertices]
        self.deck = deck
        self.top = deck[:, 2].max()
        self.edges = ConvexHull(deck[deck[:, 2] == self.top, :2]).equations
        radius = np.linalg.norm(self.vertices, axis=1).max() + self.epsilon
        self.low = deck.min(axis=0) - radius
        self.high = deck.max(axis=0) + radius
        self.departed = False

    def _inside(self, points):
        return (points[:, :2] @ self.edges[:, :2].T + self.edges[:, 2]).max() <= self.epsilon

    def start(self, pose, seq):
        points = Rotation.from_quat(pose[3:]).apply(self.vertices) + pose[:3]
        heights = points[:, 2] - self.top
        if not self._inside(points) or heights.min() < -PENETRATION_TOLERANCE_M:
            raise ValueError(f'PICKUP_PLATFORM_INITIAL:{seq}')
        self.initial = self.previous = heights
        self.departed = heights.min() > self.epsilon

    def observe(self, frame, seq):
        centre = frame[:3, 3]
        if self.departed and any(x < lo or x > hi for x, lo, hi in zip(centre, self.low, self.high)):
            return
        points = self.vertices @ frame[:3, :3].T + centre
        heights = points[:, 2] - self.top
        if heights.min() > self.epsilon:
            self.departed = True
            return
        if self.departed:
            difference = (points[:, None, :] - self.deck).reshape(-1, 3)
            if ConvexHull(difference).equations[:, 3].max() <= self.epsilon:
                raise ValueError(f'PICKUP_PLATFORM_REENTRY:{seq}')
            return
        if (heights.min() < -PENETRATION_TOLERANCE_M or not self._inside(points)
                or np.any(heights < np.maximum(self.initial, self.previous) - self.epsilon)):
            raise ValueError(f'PICKUP_PLATFORM_DEPARTURE:{seq}')
        self.previous = heights
