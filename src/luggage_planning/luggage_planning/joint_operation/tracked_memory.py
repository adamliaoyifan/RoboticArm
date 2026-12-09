"""Mutation notifications without copying container aliases.

These containers preserve builtin behavior. Notifications invalidate accounting
only; they never change search validity. Calling a base-class mutator directly
(e.g. dict.__setitem__(tracked,...)) bypasses this contract and is unsupported.
Untracked nested objects are still polled by EventMemory.
"""
from collections import OrderedDict, deque, defaultdict
from functools import wraps


class Tracked:
    """One request owns each mutable value; the reference never retains it."""
    __slots__ = ()

    def _memory(self):
        reference = getattr(self, '_memory_owner', None)
        return reference() if reference is not None else None

    def _memory_subscribe(self, memory, key):
        if key != id(self):
            raise ValueError('TRACKED_IDENTITY_MISMATCH')
        current = self._memory()
        if current is not None and current is not memory:
            raise ValueError('MUTABLE_ACCOUNTING_OWNER_CONFLICT')
        object.__setattr__(self, '_memory_owner', memory.owner_reference)

    def _memory_unsubscribe(self, memory):
        if self._memory() is memory:
            object.__setattr__(self, '_memory_owner', None)

    def _memory_changed(self):
        memory = self._memory()
        if memory is not None:
            memory.changed(id(self))


class TrackedList(Tracked, list):
    pass


class TrackedDict(Tracked, dict):
    pass


class TrackedOrderedDict(Tracked, OrderedDict):
    pass


class TrackedSet(Tracked, set):
    pass


class TrackedDeque(Tracked, deque):
    pass


class TrackedDefaultDict(Tracked, defaultdict):
    pass


class TrackedRecord(Tracked):
    """Mixin supporting both dictionary-backed and slotted mutable records."""
    __slots__ = ('_memory_owner', '__weakref__')
    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name != '_memory_owner':
            self._memory_changed()

    def __delattr__(self, name):
        object.__delattr__(self, name)
        self._memory_changed()


def _mutator(method):
    @wraps(method)
    def mutate(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        finally:
            # Extend/update can change a prefix before the input iterator raises.
            self._memory_changed()
    return mutate


# Every mutating builtin entry point, including in-place operators and __init__.
# Shared declarations keep OrderedDict/defaultdict coverage aligned with dict.
_dict_methods = ('__init__','__setitem__','__delitem__','clear','pop','popitem','setdefault','update','__ior__')
for cls, base, names in (
    (TrackedList, list, ('__init__','__setitem__','__delitem__','append','extend','insert','pop','remove','clear','reverse','sort','__iadd__','__imul__')),
    (TrackedDict, dict, _dict_methods),
    (TrackedOrderedDict, OrderedDict, (*_dict_methods,'move_to_end')),
    (TrackedDefaultDict, defaultdict, (*_dict_methods,'__missing__')),
    (TrackedSet, set, ('__init__','add','discard','remove','pop','clear','update','intersection_update','difference_update','symmetric_difference_update','__ior__','__iand__','__isub__','__ixor__')),
    (TrackedDeque, deque, ('__init__','append','appendleft','extend','extendleft','pop','popleft','clear','insert','remove','reverse','rotate','__setitem__','__delitem__','__iadd__','__imul__')),
):
    for name in names:
        setattr(cls, name, _mutator(getattr(base, name)))


# Append-only history is the dominant growing root. Report its new suffix rather
# than making EventMemory reread old trace rows on every scheduler visit.
def _append(self, value):
    list.append(self, value)
    memory = self._memory()
    if memory is not None:
        memory.append(id(self), (value,))


def _extend(self, values):
    # Preserve list.extend's streaming/partial-mutation behavior on exceptions.
    for value in values if values is not self else tuple(self):
        _append(self, value)


TrackedList.append = _append
TrackedList.extend = _extend


# Common dictionary insertion/replacement touches only the replaced edge(s).
# Deletion/update/pop remain conservative dirty notifications, preserving their
# exact builtin key identity and exception behavior.
def _setitem(base):
    conservative = _mutator(base.__setitem__)
    def assign(self, key, value):
        if not _stable_key(key):
            return conservative(self, key, value)
        exists = key in self
        removed = (base.__getitem__(self, key),) if exists else ()
        base.__setitem__(self, key, value)
        added = (value,) if exists else (key, value)
        memory = self._memory()
        if memory is not None:
            memory.replace_edges(id(self), removed, added)
    return assign


for _class, _base in ((TrackedDict, dict), (TrackedOrderedDict, OrderedDict),
                      (TrackedDefaultDict, defaultdict)):
    _class.__setitem__ = _setitem(_base)


def _stable_key(value):
    """Builtin keys have no user hash/equality callbacks mutating the container."""
    return (type(value) in (str, bytes, int, float, bool, type(None))
            or type(value) is tuple and all(_stable_key(v) for v in value))


def _setdefault(base):
    conservative = _mutator(base.setdefault)
    def insert(self, key, default=None):
        if not _stable_key(key):
            return conservative(self, key, default)
        if key in self:
            return base.__getitem__(self, key)
        self[key] = default
        return default
    return insert


for _class, _base in ((TrackedDict, dict), (TrackedOrderedDict, OrderedDict),
                      (TrackedDefaultDict, defaultdict)):
    _class.setdefault = _setdefault(_base)


_conservative_set_add = TrackedSet.add

def _set_add(self, value):
    if not _stable_key(value):
        return _conservative_set_add(self, value)
    if value in self:
        return
    set.add(self, value)
    memory = self._memory()
    if memory is not None:
        memory.append(id(self), (value,))


TrackedSet.add = _set_add


def _deque_append(method):
    def append(self, value):
        # A bounded deque can also drop the opposite endpoint. Fall back to
        # whole-container dirtiness in that less common case.
        if self.maxlen is not None:
            return _mutator(method)(self, value)
        method(self, value)
        memory = self._memory()
        if memory is not None:
            memory.append(id(self), (value,))
    return append


def _deque_pop(method):
    def pop(self):
        value = method(self)
        memory = self._memory()
        if memory is not None:
            memory.replace_edges(id(self), (value,), ())
        return value
    return pop


TrackedDeque.append = _deque_append(deque.append)
TrackedDeque.appendleft = _deque_append(deque.appendleft)
TrackedDeque.pop = _deque_pop(deque.pop)
TrackedDeque.popleft = _deque_pop(deque.popleft)
