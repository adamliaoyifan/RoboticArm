"""Independent gates for joint placement and fresh post-release evidence."""
from dataclasses import asdict, dataclass

from .runtime_profile import canonical_hash

MIN_SUPPORT_RATIO = .60
POST_PLACE_MIN_COVERAGE_RATIO = .60


def checked_ratio(name, value):
    minimum = {'min_support_ratio': MIN_SUPPORT_RATIO,
               'post_place_min_coverage_ratio': POST_PLACE_MIN_COVERAGE_RATIO}[name]
    if not isinstance(value, (int, float, str)) or isinstance(value, bool) or not minimum <= float(value) <= 1.:
        raise ValueError(f'INVALID_OPERATION_RATIO:{name}')
    return float(value)


@dataclass(frozen=True)
class OperationRatios:
    min_support_ratio: float = MIN_SUPPORT_RATIO
    post_place_min_coverage_ratio: float = POST_PLACE_MIN_COVERAGE_RATIO

    def __post_init__(self):
        for name, value in asdict(self).items():
            object.__setattr__(self, name, checked_ratio(name, value))

    @classmethod
    def from_config(cls, config):
        return cls(config.get('min_support_ratio', MIN_SUPPORT_RATIO),
                   config.get('post_place_min_coverage_ratio', POST_PLACE_MIN_COVERAGE_RATIO))

    @property
    def digest(self):
        return canonical_hash(asdict(self))


def ratio_overrides(min_support_ratio=None, post_place_min_coverage_ratio=None):
    values = dict(min_support_ratio=min_support_ratio,
                  post_place_min_coverage_ratio=post_place_min_coverage_ratio)
    return {key: checked_ratio(key, value) for key, value in values.items() if value is not None}


def ratio_receipt(config):
    ratios = OperationRatios.from_config(config)
    values = asdict(ratios)
    return dict(resolved=values, setting_sources={name: config.sources[name] for name in values},
                operation_ratios_sha256=ratios.digest)


def replay_ratios(launch):
    config = launch['resolved']
    if 'post_place_min_coverage_ratio' not in config and 'operation_ratios_sha256' not in launch:
        # Old releases wired the support setting to the observation gate alone.
        return OperationRatios(MIN_SUPPORT_RATIO, config.get('min_support_ratio', MIN_SUPPORT_RATIO))
    ratios = OperationRatios.from_config(config)
    if (not {'min_support_ratio', 'post_place_min_coverage_ratio'} <= config.keys()
            or ratios.digest != launch.get('operation_ratios_sha256')):
        raise ValueError('OPERATION_RATIO_DIGEST_MISMATCH')
    return ratios
