"""Request-owned reuse of exact observed contact geometry, never quality evidence.

Discard the cache with its preparation request. Domain records are immutable;
model fields are snapshotted because ContactModel itself permits mutation. Yaw
and centre keys retain exact floating point values, without angle normalization
or coordinate quantization. Target ordering and checked-centre budgets belong
to candidates.py, not this cache.
"""
import copy

import numpy as np

from luggage_perception.observed_contact_footprint import (
    check_observed_contact_footprint, project_contact_footprint,
)
from luggage_planning.joint_operation.contact_observation import contact_matrix


def _exact(value):
    if isinstance(value, (float, np.floating)):
        return ('float', float(value).hex())
    if isinstance(value, (tuple, list)):
        return tuple(_exact(item) for item in value)
    return value


def _readonly(array):
    array.setflags(write=False)
    return array


class _ContactGeometry:
    def __init__(self, domain, model, yaw, owner):
        self.domain = domain
        self.model = copy.deepcopy(model)
        self.yaw = yaw
        self.owner = owner
        self.predicates = {}
        self.vertices = project_contact_footprint(
            domain, self.model, contact_matrix(domain, (0., 0.), yaw))
        self.lower = self.upper = self.centres = None
        if self.vertices is None:
            return
        _readonly(self.vertices)
        self.lower = _readonly(np.asarray(domain.origin_uv_top_m)-self.vertices.min(axis=0))
        self.upper = _readonly(np.asarray(domain.origin_uv_top_m)
            + np.asarray(domain.shape)*domain.cell_size_m-self.vertices.max(axis=0))
        if np.any(self.lower > self.upper):
            return
        uv = owner._grid(domain)
        self.centres = _readonly(uv[np.all((uv >= self.lower) & (uv <= self.upper), axis=1)])

    def coverage(self, point):
        key = _exact(tuple(point))
        if key in self.predicates:
            self.owner._counts['predicate_hits'] += 1
            return self.predicates[key]
        result = check_observed_contact_footprint(
            self.domain, self.model, contact_matrix(self.domain, point, self.yaw))
        self.predicates[key] = result
        self.owner._counts['predicate_computations'] += 1
        return result


class ContactSearchCache:
    """One preparation request's exact-input cache and computation counters.

    stats() is a detached dictionary; counts describe actual cached work. They
    must not replace ContactProposal.checked_centres, which counts attempts
    against the existing logical search budget even when a predicate is reused.
    projection_* counts the relative footprint prepared at the plane origin;
    each predicate miss still includes the original checker's pose projection.
    Single-owner use matches the preparation generator; no global cache exists.
    """
    def __init__(self):
        self._domain_keys = {}
        self._grids = {}
        self._geometry = {}
        self._counts = {name: 0 for name in (
            'grid_computations', 'grid_hits', 'projection_computations',
            'projection_hits', 'predicate_computations', 'predicate_hits')}

    def _domain_key(self, domain):
        # Retain the immutable record so Python cannot recycle its object ID.
        entry = self._domain_keys.get(id(domain))
        if entry is None:
            entry = (domain, domain.digest())
            self._domain_keys[id(domain)] = entry
        return entry[1]

    def _grid(self, domain):
        key = self._domain_key(domain)
        if key in self._grids:
            self._counts['grid_hits'] += 1
            return self._grids[key]
        centres = np.argwhere(domain.cells())
        uv = np.asarray(domain.origin_uv_top_m)+(centres+.5)*domain.cell_size_m
        self._grids[key] = _readonly(uv)
        self._counts['grid_computations'] += 1
        return uv

    def bind(self, domain, model, yaw):
        model_key = tuple((name, _exact(value)) for name, value in sorted(model.as_dict().items()))
        key = (self._domain_key(domain), model_key, _exact(yaw))
        if key in self._geometry:
            self._counts['projection_hits'] += 1
            return self._geometry[key]
        geometry = _ContactGeometry(domain, model, yaw, self)
        self._geometry[key] = geometry
        self._counts['projection_computations'] += 1
        return geometry

    def stats(self):
        return dict(self._counts)
