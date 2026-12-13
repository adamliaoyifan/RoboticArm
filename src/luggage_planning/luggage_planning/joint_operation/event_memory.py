"""Incremental reachable-object graph, with conservative untracked-writer fallback.

Immutable nodes are inspected once. Tracked mutable nodes notify dirtiness;
plain mutable objects remain polled at each boundary, including nested values.
Thus migration can preserve aliases instead of secretly copying caller containers.
The old scanner remains the independent shadow oracle. No validity/cache policy
lives here. Callers serialize mutations and reads using the session lock.
"""
from collections import Counter, deque
from array import array
from dataclasses import dataclass, is_dataclass
from enum import Enum
import sys
import time
import weakref
from .incremental_memory import IncrementalMemory
from .node_registry import NodeRegistry
from .immutable_joint_path import ImmutableJointPath


@dataclass(slots=True)
class _Entry:
    value: object
    size: int
    children: dict
    references: int = 0
    edge_bytes: int = 0
    tracking_bytes: int = 0


class _Leaf:
    """Atomic immutable payload needs no per-object child table or size field."""
    __slots__ = ('value', 'references')
    children = ()
    edge_bytes = tracking_bytes = 0

    def __init__(self, value):
        self.value = value
        self.references = 0

    @property
    def size(self):
        return IncrementalMemory._size(self.value)


class EventMemory:
    def __init__(self):
        self.owner_reference = weakref.ref(self)
        self.invalid = False
        self.nodes = NodeRegistry()
        self.roots = Counter()
        self.polled = set()
        self.dirty = set()
        self.appended = {}
        self.removed = {}
        self.payload_bytes = 0
        self.node_index_bytes = 0
        self.indexed_objects = 0
        self.has_cycles = False
        self.retired_since_compaction = 0

    @staticmethod
    def _mutable(value):
        if isinstance(value, (str, bytes, int, float, bool, Enum, ImmutableJointPath)) or value is None:
            return False
        if is_dataclass(value):
            return not value.__dataclass_params__.frozen
        return isinstance(value, (dict, list, set, deque))

    @staticmethod
    def _fee(node):
        return (sys.getsizeof(node) + (0 if node.children is _Leaf.children else sys.getsizeof(node.children))
                + 64 + node.edge_bytes + node.tracking_bytes)

    @staticmethod
    def _edges(node):
        return node.children.items() if isinstance(node.children, dict) else Counter(node.children).items()

    def _build(self, value, visiting):
        key = id(value)
        if key in self.nodes:
            if key in visiting:
                self.has_cycles = True
            return key
        if value is None or isinstance(value, (str, bytes, int, float, bool, Enum)):
            node = _Leaf(value)
            self.nodes[key] = node
            self.payload_bytes += node.size
            self.indexed_objects += 1
            self.node_index_bytes += self._fee(node)
            return key
        node = _Entry(value, IncrementalMemory._size(value), {})
        self.nodes[key] = node
        self.payload_bytes += node.size
        self.indexed_objects += 1
        if self._mutable(value):
            # Tracking is optional; unknown mutable writers cannot become invisible.
            subscribe = getattr(value, '_memory_subscribe', None)
            if subscribe is None:
                self.polled.add(key)
            else:
                subscribe(self, key)
                # Builtin subclasses have an attribute dictionary outside their
                # payload shell. Dataclass dictionaries are already payload.
                if not is_dataclass(value):
                    attributes = getattr(value, "__dict__", None)
                    if attributes is not None:
                        node.tracking_bytes = sys.getsizeof(attributes)
                # Subscription may grow a tracked dataclass __dict__. Charge
                # its final physical shell before the independent oracle runs.
                size = IncrementalMemory._size(value)
                self.payload_bytes += size - node.size
                node.size = size
        visiting.add(key)
        for child in IncrementalMemory._fields(value):
            child_key = self._build(child, visiting)
            node.children[child_key] = node.children.get(child_key, 0)+1
            self.nodes[child_key].references += 1
        visiting.remove(key)
        if self._mutable(value) and not is_dataclass(value):
            node.edge_bytes = sum(sys.getsizeof(k)+sys.getsizeof(v) for k,v in node.children.items())
        else:
            node.children = array('Q', (k for k,v in node.children.items() for _ in range(v))) if node.children else ()
        self.node_index_bytes += self._fee(node)
        return key

    def changed(self, key):
        if key in self.nodes:
            self.dirty.add(key)

    def append(self, key, values):
        if key in self.nodes:
            self.appended.setdefault(key, []).extend(values)

    def replace_edges(self, key, removed, added):
        if key in self.nodes:
            self.removed.setdefault(key, []).extend(removed)
            self.append(key, added)

    def _check_new_cycle(self, parent, child):
        # Reference counting alone cannot reclaim a cycle introduced after the
        # initial snapshot. Inspect only a newly linked subgraph, never all roots.
        if child == parent:
            self.has_cycles = True
        if self.has_cycles or not self.nodes[child].children:
            return
        pending, seen = [child], set()
        while pending:
            current = pending.pop()
            if current == parent:
                self.has_cycles = True
                return
            if current not in seen:
                seen.add(current)
                pending.extend(self.nodes[current].children)

    def _append(self, key, values, removed=()):
        if key not in self.nodes:
            return
        node = self.nodes[key]
        self.node_index_bytes -= self._fee(node)
        for value in values:
            child = self._build(value, set())
            previous = node.children.get(child)
            if previous is None:
                self._check_new_cycle(key, child)
            if previous is not None:
                node.edge_bytes -= sys.getsizeof(previous)
            else:
                node.edge_bytes += sys.getsizeof(child)
            node.children[child] = (previous or 0)+1
            node.edge_bytes += sys.getsizeof(node.children[child])
            self.nodes[child].references += 1
        for value in removed:
            child = id(value)
            previous = node.children[child]
            node.edge_bytes -= sys.getsizeof(previous)
            if previous == 1:
                del node.children[child]
                node.edge_bytes -= sys.getsizeof(child)
            else:
                node.children[child] = previous-1
                node.edge_bytes += sys.getsizeof(previous-1)
            self._release(child, 1)
        size = IncrementalMemory._size(node.value)
        self.payload_bytes += size-node.size
        node.size = size
        self.node_index_bytes += self._fee(node)

    def _release(self, key, count):
        node = self.nodes[key]
        node.references -= count
        if node.references:
            return
        self._discard(key)
        for child, multiplicity in self._edges(node):
            self._release(child, multiplicity)

    def _discard(self, key):
        node = self.nodes.pop(key)
        self.retired_since_compaction += 1
        unsubscribe = getattr(node.value, '_memory_unsubscribe', None)
        if unsubscribe is not None:
            unsubscribe(self)
        self.payload_bytes -= node.size
        self.node_index_bytes -= self._fee(node)
        self.polled.discard(key)
        self.dirty.discard(key)
        self.appended.pop(key, None)
        self.removed.pop(key, None)

    def _refresh(self, key):
        node = self.nodes.get(key)
        if node is None:
            return
        fields = IncrementalMemory._fields(node.value)
        size = IncrementalMemory._size(node.value)
        # Plain external containers must still be inspected, but an unchanged
        # identity multiset needs no graph rebuild or reference-count updates.
        # The mutable map already IS the exact edge-count table: do not copy
        # it through items() on every unchanged external-container poll.
        if not fields and not node.children and size == node.size:
            return
        previous = node.children if isinstance(node.children, dict) else Counter(node.children)
        children = Counter(map(id, fields))
        if size == node.size and children == previous:
            return
        self.node_index_bytes -= self._fee(node)
        added = {child: count - previous.get(child, 0)
                 for child, count in children.items() if count > previous.get(child, 0)}
        # Existing edges keep their strong references. Build only newly linked
        # identities, once even when the same object appears in several fields.
        # Acquire every added edge before releasing any removed edge: moving a
        # shared descendant between parents must never discard its live graph.
        for value in fields:
            child = id(value)
            count = added.pop(child, 0)
            if count:
                self._build(value, set())
                self._check_new_cycle(key, child)
                self.nodes[child].references += count
        if is_dataclass(node.value):
            # Record fields change only as a whole via __setattr__. A packed
            # edge vector avoids one hash table and boxed count per field.
            node.children = array('Q', (k for k,v in children.items() for _ in range(v))) if children else ()
            node.edge_bytes = 0
        else:
            node.children = dict(children)
            node.edge_bytes = sum(sys.getsizeof(k)+sys.getsizeof(v) for k,v in node.children.items())
        size = IncrementalMemory._size(node.value)
        self.payload_bytes += size-node.size
        node.size = size
        self.node_index_bytes += self._fee(node)
        for child, count in previous.items():
            removed = count - children.get(child, 0)
            if removed > 0:
                self._release(child, removed)

    def _collect_cycles(self):
        live, stack = set(), list(self.roots)
        while stack:
            key = stack.pop()
            if key in live:
                continue
            live.add(key)
            stack.extend(self.nodes[key].children)
        dead = set(self.nodes)-live
        for key in dead:
            for child, count in self._edges(self.nodes[key]):
                if child in live:
                    self.nodes[child].references -= count
        for key in dead:
            self._discard(key)

    def root_details(self, roots):
        """Explicit report-only first-owner attribution, outside scheduler checks."""
        seen, rows = set(), {}
        for name, value in roots:
            count = size = index_size = 0
            stack = [id(value)]
            while stack:
                key = stack.pop()
                if key in seen:
                    continue
                seen.add(key)
                node = self.nodes[key]
                count += 1
                size += node.size
                index_size += self._fee(node)
                stack.extend(node.children)
            rows[name] = dict(objects=count, bytes=size, node_index_bytes=index_size,
                              scope='unique_payload_first_owner')
        return rows

    def measure(self, roots, *, detailed=False):
        if self.invalid:
            raise RuntimeError("MEMORY_ACCOUNTING_INVALID")
        try:
            return self._measure(roots, detailed=detailed)
        except Exception:
            # A failed subscription/build may have added only part of a graph.
            # Never let it subsequently authorize a resource decision.
            self.invalid = True
            raise

    def _measure(self, roots, *, detailed=False):
        start, cpu, process = time.monotonic(), time.thread_time(), time.process_time()
        before = self.indexed_objects
        roots = tuple(roots)
        # All untracked mutable objects must still be polled. For a wholly
        # tracked graph, unchanged roots and empty mutation queues prove there
        # is no allocation/ownership work to repeat at this boundary.
        current_ids = Counter(id(value) for _, value in roots)
        unchanged = (current_ids == self.roots and not self.polled
                     and not self.dirty and not self.appended and not self.removed)
        current = (current_ids if unchanged else
                   Counter(self._build(value, set()) for _, value in roots))
        for key, count in (current-self.roots).items():
            self.nodes[key].references += count
        for key, count in (self.roots-current).items():
            self._release(key, count)
        self.roots = current
        pending = set(self.polled) | self.dirty
        appends, self.appended = self.appended, {}
        removes, self.removed = self.removed, {}
        for key, values in appends.items():
            if key not in pending:
                self._append(key, values, removes.get(key, ()))
        self.dirty.clear()
        for key in pending:
            self._refresh(key)
        if self.has_cycles and not unchanged:
            self._collect_cycles()
        # Compact only after enough graph removals to amortize the live-entry
        # copy. A small churn batch must not rescan a large registry. This is
        # capacity maintenance, not eviction; entries/refs/order are preserved.
        if self.retired_since_compaction >= max(4096, len(self.nodes)):
            self.nodes = self.nodes.compacted()
            self.retired_since_compaction = 0
        overhead = (sys.getsizeof(self.retired_since_compaction) + sys.getsizeof(_Leaf.children) + sys.getsizeof(self.owner_reference) + self.node_index_bytes + sys.getsizeof(self.nodes) + sys.getsizeof(self.roots)
                    + sys.getsizeof(self.polled) + sys.getsizeof(self.dirty) + sys.getsizeof(self.appended) + sys.getsizeof(self.removed))
        details = self.root_details(roots) if detailed else {}
        end = time.monotonic()
        return dict(bytes=self.payload_bytes+overhead, payload_bytes=self.payload_bytes,
            index_bytes=overhead, objects=len(self.nodes), immutable_objects=len(self.nodes)-len(self.polled),
            visited_mutable_objects=len(pending), newly_indexed_objects=self.indexed_objects-before,
            roots=details, attribution='event_graph; untracked_mutables_polled',
            wall_s=end-start, thread_cpu_s=time.thread_time()-cpu, process_cpu_s=time.process_time()-process,
            t_start=start, t_end=end, fallback_mutable_objects=len(self.polled))
