"""Request-local accounting of immutable ownership and live mutable references.

Only recursively immutable values are memoized. Mutable containers are inspected
at each boundary, so an externally retained list/dict cannot grow invisibly.
Reference counts cover shared immutable subgraphs, including sharing between
results and an incumbent. No global cache and no id-only weak ownership.
"""
from dataclasses import dataclass, fields, is_dataclass
from collections import deque
from enum import Enum
import sys
import time
from .immutable_joint_path import ImmutableJointPath


@dataclass(slots=True)
class _Node:
    value: object
    size: int
    children: tuple
    references: int = 0


class IncrementalMemory:
    def __init__(self):
        self.nodes = {}
        self.roots = set()
        self.immutable_bytes = 0
        self.index_bytes = 0
        self.indexed_objects = 0

    @staticmethod
    def _fields(value):
        # Exact built-ins cannot be dataclasses. Keep the original dataclass
        # precedence below for subclasses that may define additional fields.
        if type(value) is ImmutableJointPath:
            return (value.buffer,)
        kind = type(value)
        if kind is dict:
            return tuple(part for pair in value.items() for part in pair)
        if kind in (tuple, list, set, frozenset, deque):
            return tuple(value)
        if is_dataclass(value) and not isinstance(value, type):
            return tuple(getattr(value, field.name) for field in fields(value))
        if isinstance(value, dict):
            return tuple(part for pair in value.items() for part in pair)
        if isinstance(value, (tuple, list, set, frozenset, deque)):
            return tuple(value)
        return ()

    @staticmethod
    def _size(value):
        size = sys.getsizeof(value)
        if type(value) in (tuple, list, dict, set, frozenset, deque,
                           str, bytes, int, float, bool, type(None)):
            return size
        if is_dataclass(value) and not isinstance(value, type) and hasattr(value, '__dict__'):
            size += sys.getsizeof(value.__dict__)
        return size

    def _index(self, value, probing, created):
        key = id(value)
        if key in self.nodes:
            return key
        # Cached boundaries need no cycle-probe allocation. Preserve the same
        # per-recursion probe for new values, including mutable descendants.
        if probing is None:
            probing = set()
        if key in probing:
            return None  # A mutable/cyclic graph must be traversed, not cached.
        atom = value is None or isinstance(value, (str, bytes, int, float, bool, Enum))
        frozen_record = (not atom and is_dataclass(value) and not isinstance(value, type)
                         and value.__dataclass_params__.frozen)
        if not atom and not isinstance(value, (tuple, frozenset, ImmutableJointPath)) and not frozen_record:
            return None
        probing.add(key)
        children = []
        if not atom:
            for child in self._fields(value):
                child_key = self._index(child, probing, created)
                if child_key is None:
                    probing.remove(key)
                    return None
                children.append(child_key)
        probing.remove(key)
        node = _Node(value, self._size(value), tuple(set(children)))
        self.nodes[key] = node
        created.add(key)
        self.indexed_objects += 1
        # Charge index entries as well as payloads. Dict capacity is charged
        # separately; this allowance covers key/reference-count integer storage.
        self.index_bytes += sys.getsizeof(node) + sys.getsizeof(node.children) + 64
        return key

    def _retain(self, key):
        node = self.nodes[key]
        node.references += 1
        if node.references == 1:
            self.immutable_bytes += node.size
            for child in node.children:
                self._retain(child)

    def _release(self, key):
        node = self.nodes[key]
        node.references -= 1
        if node.references == 0:
            self.immutable_bytes -= node.size
            for child in node.children:
                self._release(child)
            self._discard(key)

    def _discard(self, key):
        node = self.nodes.pop(key)
        self.index_bytes -= sys.getsizeof(node) + sys.getsizeof(node.children) + 64

    def measure(self, roots):
        began, cpu, process_cpu = time.monotonic(), time.thread_time(), time.process_time()
        live_roots, seen, created = set(), set(), set()
        mutable_bytes = 0
        mutable_objects = 0
        indexed_before = self.indexed_objects

        def visit(value):
            nonlocal mutable_bytes, mutable_objects
            key = id(value)
            if key in seen:
                return
            seen.add(key)
            immutable = self._index(value, None, created)
            if immutable is not None:
                live_roots.add(immutable)
                return
            mutable_objects += 1
            mutable_bytes += self._size(value)
            for child in self._fields(value):
                visit(child)

        # Mutable accounting metadata is bounded; results' heavy immutable
        # descendants stop traversal immediately on all subsequent calls.
        root_rows = {}
        for name, value in roots:
            before_objects, before_bytes = len(seen), mutable_bytes
            before_roots = len(live_roots)
            visit(value)
            root_rows[name] = dict(objects=len(seen)-before_objects,
                bytes=mutable_bytes-before_bytes,
                immutable_boundary_references=len(live_roots)-before_roots)

        for key in live_roots - self.roots:
            self._retain(key)
        for key in self.roots - live_roots:
            self._release(key)
        self.roots = live_roots
        for key in created:
            if key in self.nodes and self.nodes[key].references == 0:
                self._discard(key)
        overhead = self.index_bytes + sys.getsizeof(self.nodes) + sys.getsizeof(self.roots)
        ended = time.monotonic()
        thread_ended, process_ended = time.thread_time(), time.process_time()
        return dict(bytes=self.immutable_bytes + mutable_bytes + overhead,
                    payload_bytes=self.immutable_bytes + mutable_bytes,
                    index_bytes=overhead, objects=len(self.nodes) + mutable_objects,
                    immutable_objects=len(self.nodes), visited_mutable_objects=mutable_objects,
                    newly_indexed_objects=self.indexed_objects-indexed_before,
                    roots=root_rows, attribution='incremental_unique_ownership; roots_are_boundary_visits',
                    wall_s=ended-began, thread_cpu_s=thread_ended-cpu,
                    t_start=began, t_end=ended, process_cpu_s=process_ended-process_cpu)
