"""Diagnostic provenance of consumed witnesses; never an eviction authority.

The scheduler records dispatch responses and composites explicitly inherit only
their selected inputs. Weak identities prevent diagnostics from extending native
payload ownership; identity checks reject reused ids after a response dies.
"""
from .tracked_memory import TrackedDict, TrackedRecord


from dataclasses import dataclass, field
import weakref


@dataclass
class DirectDependencies(TrackedRecord):
    responses: dict = field(default_factory=TrackedDict)
    branches: dict = field(default_factory=TrackedDict)
    seeds: dict = field(default_factory=TrackedDict)

    def record(self, value, result_ref, role):
        if value is not None and result_ref:
            self._store(value, ((result_ref, role),))

    def _store(self, value, refs):
        try:
            identity = weakref.ref(value)
        except TypeError:
            # Some offline port doubles are not weak-referenceable. Their
            # strong identity remains visible to normal memory accounting.
            identity = value
        self.responses[id(value)] = (identity, refs)

    def refs(self, value):
        row = self.responses.get(id(value))
        if row is None:
            return ()
        identity = row[0]() if isinstance(row[0], weakref.ReferenceType) else row[0]
        return row[1] if identity is value else ()

    def derive(self, value, *inputs):
        refs = tuple(sorted({ref for item in inputs for ref in self.refs(item)}))
        self._store(value, refs)
        return value

    def adopted(self, pick, place, align, carry, certificate):
        tagged = []
        for branch, legs in ((pick, ('pick_contact', 'pick_lift')),
                             (place, ('place_release', 'place_retreat'))):
            for ref, role in self.branches.get(branch.branch_id, ()):
                tagged.append((ref, role, legs))
        for value, legs in ((align, ('align',)), (carry, ('carry',)),
                            (certificate, ('whole_plan',))):
            tagged.extend((ref, role, legs) for ref, role in self.refs(value))
        return self.rows(tagged)

    @staticmethod
    def rows(tagged):
        # A shared witness appears once, retaining all of its consumed roles.
        grouped = {}
        for ref, role, legs in tagged:
            roles, used_legs = grouped.setdefault(ref, (set(), set()))
            roles.add(role)
            used_legs.update(legs)
        return tuple(dict(result_ref=ref, roles=sorted(roles), legs=sorted(legs))
                     for ref, (roles, legs) in sorted(grouped.items()))
