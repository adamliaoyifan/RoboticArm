"""Mutation notifications without copying container aliases.

These containers preserve builtin behavior. Notifications invalidate accounting
only; they never change search validity. Calling a base-class mutator directly
(e.g. dict.__setitem__(tracked,...)) bypasses this contract and is unsupported.
Untracked nested objects are still polled by EventMemory.
"""
from collections import OrderedDict, deque, defaultdict
from functools import wraps
import weakref


class Tracked:
    def _memory_subscribe(self, memory, key):
        listeners = self.__dict__.setdefault('_memory_listeners', {})
        listeners[weakref.ref(memory)] = key

    def _memory_unsubscribe(self, memory):
        self.__dict__.get('_memory_listeners', {}).pop(weakref.ref(memory), None)

    def _memory_changed(self):
        listeners = self.__dict__.get('_memory_listeners', {})
        for reference, key in tuple(listeners.items()):
            memory = reference()
            if memory is None:
                listeners.pop(reference, None)
            else:
                memory.changed(key)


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
    """Mixin for mutable dataclasses; initialized fields remain ordinary values."""
    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name != '_memory_listeners':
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
    for reference, key in tuple(self.__dict__.get('_memory_listeners', {}).items()):
        memory = reference()
        if memory is not None:
            memory.append(key, (value,))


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
    def assign(self, key, value):
        exists = key in self
        removed = (base.__getitem__(self, key),) if exists else ()
        base.__setitem__(self, key, value)
        added = (value,) if exists else (key, value)
        for reference, owner_key in tuple(self.__dict__.get('_memory_listeners', {}).items()):
            memory = reference()
            if memory is not None:
                memory.replace_edges(owner_key, removed, added)
    return assign


for _class, _base in ((TrackedDict, dict), (TrackedOrderedDict, OrderedDict),
                      (TrackedDefaultDict, defaultdict)):
    _class.__setitem__ = _setitem(_base)
