"""Bounded request-owned reuse of exact frontier geometry calculations.

Complete private comparison bytes include every input field and floating sign.
Only immutable digests/bounds are retained; these are proposals, not admission
or certification decisions. SearchSession explicitly owns the accounting roots.
"""
from contextvars import ContextVar
from dataclasses import dataclass, field
from functools import wraps
import pickle

from .tracked_memory import TrackedOrderedDict, TrackedRecord

_CURRENT = ContextVar('frontier_inputs', default=None)
_MISSING = object()
# Each operation retains at most 128 small entries and 1 MiB of full input keys.
# Oversized inputs still execute normally; cache eviction never removes work.
_MAX_ENTRIES = 128
_MAX_KEY_BYTES = 1024 * 1024


@dataclass
class _Memo(TrackedRecord):
    entries: TrackedOrderedDict = field(default_factory=TrackedOrderedDict)
    key_bytes: int = 0

    def evaluate(self, key, key_bytes, compute):
        value = self.entries.get(key, _MISSING)
        if value is not _MISSING:
            self.entries.move_to_end(key)
            return value[1]
        value = compute()
        if key_bytes <= _MAX_KEY_BYTES:
            while self.entries and (len(self.entries) >= _MAX_ENTRIES or
                                    self.key_bytes + key_bytes > _MAX_KEY_BYTES):
                _, (old_bytes, _) = self.entries.popitem(last=False)
                self.key_bytes -= old_bytes
            self.entries[key] = (key_bytes, value)
            self.key_bytes += key_bytes
        return value


@dataclass(frozen=True)
class _Inputs:
    bounds: _Memo = field(default_factory=_Memo)
    digests: _Memo = field(default_factory=_Memo)


def attachment_digest(geometry):
    owner = _CURRENT.get()
    if owner is None:
        return geometry.digest()
    # Re-read the complete object on every lookup, including nested envelopes.
    key = pickle.dumps(geometry, protocol=5)
    return owner.digests.evaluate(key, len(key), geometry.digest)


def reuse_bounds(function):
    @wraps(function)
    def bounds(*args, **kwargs):
        owner = _CURRENT.get()
        if owner is None:
            return function(*args, **kwargs)
        key = pickle.dumps((args, kwargs), protocol=5)
        # The original operation returns None or tuples of immutable scalars.
        # Exceptions are never cached, and no stop/admission result is reused.
        return owner.bounds.evaluate((function, key), len(key),
                                     lambda: function(*args, **kwargs))
    return bounds


def current_entries():
    owner = _CURRENT.get()
    return (owner,) if owner is not None else ()


def request_frontier_inputs(function):
    @wraps(function)
    def run(*args, **kwargs):
        token = _CURRENT.set(_Inputs())
        try:
            return function(*args, **kwargs)
        finally:
            _CURRENT.reset(token)
    return run
