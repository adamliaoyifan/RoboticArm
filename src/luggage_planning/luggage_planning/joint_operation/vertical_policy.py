"""Versioned vertical-operation policy: loaded once at startup, immutable.

The policy is launch configuration, never map identity: it enters no scene
or map digest, and switching it requires restarting every consumer.
"""
import hashlib
import json
import math
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

POLICY_VERSION = 1
# Compatible defaults mirror the frozen pre-V1 constants: the C++ decision
# core's 50 mm release displacement, search_config.json's
# tool_arm_planning_margin_m and the launch-composed collision margins.
LEGACY_RELEASE_GAP_M = 0.050
LEGACY_TOOL_ARM_PLANNING_MARGIN_M = 0.002
LEGACY_COLLISION_MARGIN_M = 0.0
LEGACY_VERTICAL_COLLISION_MARGIN_M = 0.0
MAX_RELEASE_GAP_CANDIDATES = 8
MAX_VERTICAL_PROFILES = 16
RELEASE_GAP_CEILING_M = 0.050
MIN_PROFILE_ENTRY_OR_RETREAT_M = 0.020
MODES = ('legacy', 'adaptive')
GUIDE_FAMILIES = ('legacy', 'adaptive')
_PROFILE_FIELDS = ('name', 'crossing_above_settled_m', 'entry_above_release_m',
                   'retreat_above_release_m')


@dataclass(frozen=True)
class VerticalProfile:
    name: str
    crossing_above_settled_m: float
    entry_above_release_m: float
    retreat_above_release_m: float


@dataclass(frozen=True)
class VerticalPolicy:
    mode: str
    guide_family: str
    release_gap_candidates_m: tuple
    profiles: tuple


@dataclass(frozen=True)
class CollisionPolicy:
    tool_arm_planning_margin_m: float
    collision_margin_m: float
    vertical_collision_margin_m: float


@dataclass(frozen=True)
class EffectivePolicy:
    version: int
    vertical: VerticalPolicy
    collision: CollisionPolicy

    def as_dict(self):
        """JSON-typed view; the digest is deliberately not part of it."""
        return {
            'version': self.version,
            'vertical': {
                'mode': self.vertical.mode,
                'guide_family': self.vertical.guide_family,
                'release_gap_candidates_m': list(self.vertical.release_gap_candidates_m),
                'profiles': [dict(zip(_PROFILE_FIELDS, (p.name, p.crossing_above_settled_m,
                                                        p.entry_above_release_m,
                                                        p.retreat_above_release_m)))
                             for p in self.vertical.profiles],
            },
            'collision': {
                'tool_arm_planning_margin_m': self.collision.tool_arm_planning_margin_m,
                'collision_margin_m': self.collision.collision_margin_m,
                'vertical_collision_margin_m': self.collision.vertical_collision_margin_m,
            },
        }

    @cached_property
    def digest(self):
        payload = json.dumps(self.as_dict(), sort_keys=True, separators=(',', ':'))
        return hashlib.sha256(payload.encode()).hexdigest()


def compatible_default_policy():
    return EffectivePolicy(version=POLICY_VERSION,
        vertical=VerticalPolicy(mode='legacy', guide_family='legacy',
            release_gap_candidates_m=(LEGACY_RELEASE_GAP_M,), profiles=()),
        collision=CollisionPolicy(tool_arm_planning_margin_m=LEGACY_TOOL_ARM_PLANNING_MARGIN_M,
            collision_margin_m=LEGACY_COLLISION_MARGIN_M,
            vertical_collision_margin_m=LEGACY_VERTICAL_COLLISION_MARGIN_M))


def default_policy_path():
    return Path(get_package_share_directory('luggage_planning')) / 'config' / 'vertical_policy.yaml'


def policy_path(path):
    if path == 'builtin_adaptive':
        return default_policy_path().with_name('vertical_adaptive.yaml')
    return Path(path).resolve()


class _PolicyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        if len(mapping) != len(node.value):
            _reject('VERTICAL_POLICY_DUPLICATE_FIELD', str(node.start_mark))
        if not all(isinstance(key, str) for key in mapping):
            _reject('VERTICAL_POLICY_UNKNOWN_FIELD', 'field names must be strings')
        return mapping


def load_policy(path=None):
    """Parse one policy file; an absent path is the compatible default."""
    if path is None or not str(path).strip():
        return compatible_default_policy()
    file = policy_path(path)
    try:
        text = file.read_text()
    except OSError as error:
        _reject('VERTICAL_POLICY_UNREADABLE', f'{file}: {error}')
    try:
        document = yaml.load(text, Loader=_PolicyLoader)
    except yaml.YAMLError as error:
        _reject('VERTICAL_POLICY_MALFORMED_YAML', str(error))
    return parse_policy(document)


def parse_policy(document):
    if not isinstance(document, dict):
        _reject('VERTICAL_POLICY_DOCUMENT_REQUIRED', 'top level must be a mapping')
    _section('policy', document, ('version', 'vertical', 'collision'),
             ('version', 'vertical', 'collision'))
    version = document['version']
    if isinstance(version, bool) or not isinstance(version, int) or version != POLICY_VERSION:
        _reject('VERTICAL_POLICY_VERSION_UNSUPPORTED', f'{version!r} != {POLICY_VERSION}')
    return EffectivePolicy(version=version, vertical=_vertical_policy(document['vertical']),
                           collision=_collision_policy(document['collision']))


def resolve_runtime_policy(config):
    """Bind experimental guides only to the observed C++ simulation."""
    policy = load_policy(config.get('operation_vertical_policy_file'))
    if policy == compatible_default_policy():
        return policy
    if (str(config.get('operation_cpp_decision', '')).lower() != 'true'
            or config.get('occupancy_backend') != 'observer'
            or config.get('operation_atlas_mode') != 'disabled'
            or config.get('trajectory_postprocess_backend') != 'off'
            or policy.vertical.mode != 'adaptive' or policy.vertical.guide_family != 'adaptive'):
        raise ValueError('VERTICAL_POLICY_REQUIRES_OBSERVED_CPP')
    return policy


def _reject(code, detail):
    raise ValueError(f'{code}: {detail}')


def _section(where, value, required, allowed):
    if not isinstance(value, dict):
        _reject('VERTICAL_POLICY_MAPPING_REQUIRED', f'{where} must be a mapping')
    unknown = sorted(set(value) - set(allowed))
    if unknown:
        _reject('VERTICAL_POLICY_UNKNOWN_FIELD', f'{where} rejects {unknown}')
    missing = sorted(set(required) - set(value))
    if missing:
        _reject('VERTICAL_POLICY_MISSING_FIELD', f'{where} requires {missing}')
    return value


def _metre(where, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        _reject('VERTICAL_POLICY_NUMBER_REQUIRED', f'{where} needs a finite number, got {value!r}')
    return float(value)


def _vertical_policy(section):
    _section('vertical', section, ('mode', 'release_gap_candidates_m', 'guide_family'),
             ('mode', 'release_gap_candidates_m', 'guide_family', 'profiles'))
    mode = section['mode']
    if mode not in MODES:
        _reject('VERTICAL_POLICY_MODE_UNSUPPORTED', f'{mode!r} not in {MODES}')
    guide_family = section['guide_family']
    if guide_family not in GUIDE_FAMILIES:
        _reject('VERTICAL_POLICY_GUIDE_FAMILY_UNSUPPORTED', f'{guide_family!r} not in {GUIDE_FAMILIES}')
    gaps = section['release_gap_candidates_m']
    if not isinstance(gaps, list) or not gaps:
        _reject('VERTICAL_POLICY_GAP_SET_REQUIRED', 'release_gap_candidates_m must be a non-empty list')
    values = tuple(_metre(f'release_gap_candidates_m[{index}]', gap) for index, gap in enumerate(gaps))
    if len(values) > MAX_RELEASE_GAP_CANDIDATES:
        _reject('VERTICAL_POLICY_TOO_MANY_GAPS', f'{len(values)} > {MAX_RELEASE_GAP_CANDIDATES}')
    if any(gap <= 0. for gap in values):
        _reject('VERTICAL_POLICY_GAP_POSITIVE_REQUIRED', f'{values}')
    if any(gap > RELEASE_GAP_CEILING_M for gap in values):
        _reject('VERTICAL_POLICY_GAP_ABOVE_CEILING', f'{values} > {RELEASE_GAP_CEILING_M}')
    if len(set(values)) != len(values):
        _reject('VERTICAL_POLICY_DUPLICATE_GAP', f'{values}')
    rows = section.get('profiles', [])
    if not isinstance(rows, list):
        _reject('VERTICAL_POLICY_PROFILE_LIST_REQUIRED', 'profiles must be a list')
    profiles = tuple(_profile_row(f'profiles[{index}]', row) for index, row in enumerate(rows))
    if len(profiles) > MAX_VERTICAL_PROFILES:
        _reject('VERTICAL_POLICY_TOO_MANY_PROFILES', f'{len(profiles)} > {MAX_VERTICAL_PROFILES}')
    names = [profile.name for profile in profiles]
    if len(set(names)) != len(names):
        _reject('VERTICAL_POLICY_DUPLICATE_PROFILE_NAME', f'{names}')
    triples = [(profile.crossing_above_settled_m, profile.entry_above_release_m,
                profile.retreat_above_release_m) for profile in profiles]
    if len(set(triples)) != len(triples):
        _reject('VERTICAL_POLICY_DUPLICATE_PROFILE', f'{triples}')
    if mode == 'legacy':
        if guide_family != 'legacy' or values != (LEGACY_RELEASE_GAP_M,) or profiles:
            _reject('VERTICAL_POLICY_LEGACY_MODE_FIXED',
                    'legacy mode keeps the legacy guide family, the single '
                    f'{LEGACY_RELEASE_GAP_M} gap and no profiles')
    else:
        if LEGACY_RELEASE_GAP_M not in values:
            _reject('VERTICAL_POLICY_GAP_CONTROL_REQUIRED',
                    f'adaptive gaps must keep the {LEGACY_RELEASE_GAP_M} control')
        if guide_family == 'legacy':
            if profiles:
                _reject('VERTICAL_POLICY_PROFILES_NEED_ADAPTIVE_GUIDE',
                        'profiles belong to the adaptive guide family')
        elif not profiles:
            _reject('VERTICAL_POLICY_PROFILE_SET_REQUIRED',
                    'the adaptive guide family needs at least one profile')
    return VerticalPolicy(mode=mode, guide_family=guide_family,
                          release_gap_candidates_m=values, profiles=profiles)


def _profile_row(where, row):
    _section(where, row, _PROFILE_FIELDS, _PROFILE_FIELDS)
    name = row['name']
    if not isinstance(name, str) or not name.strip():
        _reject('VERTICAL_POLICY_PROFILE_NAME_REQUIRED', f'{where} needs a non-empty string name')
    crossing = _metre(f'{where}.crossing_above_settled_m', row['crossing_above_settled_m'])
    entry = _metre(f'{where}.entry_above_release_m', row['entry_above_release_m'])
    retreat = _metre(f'{where}.retreat_above_release_m', row['retreat_above_release_m'])
    if crossing <= 0.:
        _reject('VERTICAL_POLICY_CROSSING_POSITIVE_REQUIRED', f'{where} crossing {crossing}')
    if entry < MIN_PROFILE_ENTRY_OR_RETREAT_M or retreat < MIN_PROFILE_ENTRY_OR_RETREAT_M:
        _reject('VERTICAL_POLICY_ENTRY_RETREAT_FLOOR',
                f'{where} entry {entry} retreat {retreat} < {MIN_PROFILE_ENTRY_OR_RETREAT_M}')
    return VerticalProfile(name=name.strip(), crossing_above_settled_m=crossing,
                           entry_above_release_m=entry, retreat_above_release_m=retreat)


def _collision_policy(section):
    keys = ('tool_arm_planning_margin_m', 'collision_margin_m', 'vertical_collision_margin_m')
    _section('collision', section, keys, keys)
    tool_arm = _metre('collision.tool_arm_planning_margin_m', section['tool_arm_planning_margin_m'])
    if tool_arm < LEGACY_TOOL_ARM_PLANNING_MARGIN_M:
        _reject('VERTICAL_POLICY_TOOL_ARM_MARGIN_FLOOR', f'{tool_arm} < {LEGACY_TOOL_ARM_PLANNING_MARGIN_M}')
    horizontal = _metre('collision.collision_margin_m', section['collision_margin_m'])
    vertical = _metre('collision.vertical_collision_margin_m', section['vertical_collision_margin_m'])
    if horizontal < 0. or vertical < 0.:
        _reject('VERTICAL_POLICY_MARGIN_NONNEGATIVE_REQUIRED',
                f'horizontal {horizontal} vertical {vertical}')
    return CollisionPolicy(tool_arm_planning_margin_m=tool_arm, collision_margin_m=horizontal,
                           vertical_collision_margin_m=vertical)
