"""Bounded request-local reuse of validated contact geometry, never validity.

A contact's pickup references and attached envelope do not depend on placement.
The owning preparation pins domain, limits and observation identity. Custom pick
clearances use the uncached path; no mutable caller dictionary becomes a key.
"""
from collections import OrderedDict
from dataclasses import dataclass

from .contacts import grasp_for_contact
from ..placement_prior.contracts import Transform
from ..planning_contract.attachment_geometry import freeze_geometry


@dataclass(frozen=True)
class ContactGeometry:
    grasp: object
    geometry: object
    pick_box: Transform
    geometry_digest: str


def derive_contact_geometry(domain, contact, limits, observation_id, rank, pick_clearances):
    grasp = grasp_for_contact(domain, contact, observation_id=observation_id,
                              rank=rank, pick_clearances=pick_clearances)
    tool_box = grasp.box_from_tcp.inverse()
    geometry = freeze_geometry(domain.box_wdh, tool_box.translation,
                               tool_box.quaternion_xyzw, limits)
    return ContactGeometry(grasp, geometry,
        Transform(domain.box_xyz_world, domain.box_quaternion_xyzw), geometry.digest())


class ContactBindingCache:
    """Full-value keys, bounded ownership, explicit uncached custom inputs."""
    def __init__(self, domain, limits, observation_id, *, capacity=64):
        if type(capacity) is not int or capacity < 1:
            raise ValueError('positive contact cache capacity required')
        self.domain, self.limits, self.observation_id = domain, limits, observation_id
        self.capacity = capacity
        self.entries = OrderedDict()
        self.hits = self.derivations = self.evictions = 0

    def get(self, contact, rank, pick_clearances=None):
        key = (contact, rank)
        cacheable = pick_clearances is None
        if cacheable:
            try:
                hash(key)
            except TypeError:
                cacheable = False
        if cacheable and key in self.entries:
            self.hits += 1
            self.entries.move_to_end(key)
            return self.entries[key]
        self.derivations += 1
        result = derive_contact_geometry(self.domain, contact, self.limits,
            self.observation_id, rank, pick_clearances)
        if cacheable:
            self.entries[key] = result
            if len(self.entries) > self.capacity:
                self.entries.popitem(last=False)
                self.evictions += 1
        return result

    def stats(self):
        return dict(hits=self.hits, derivations=self.derivations,
                    evictions=self.evictions, entries=len(self.entries), capacity=self.capacity)
