"""Attachment boundary policy loading; motion consumers never load margins."""
from pathlib import Path
from hashlib import sha256
import re
import yaml

from luggage_planning.planning_contract._base import ContractViolation
from luggage_description.payload_geometry.payload_envelope import (
    EnvelopeLimits, LocalAxisMarginPolicy, PlanarPaddingPolicy,
)


def load_attachment_geometry_policy(path=''):
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('luggage_planning')) / 'config' / 'attachment_geometry.yaml'
    try:
        path = Path(path)
        raw = path.read_bytes()
        binding = re.fullmatch(r'attachment-([a-f0-9]{64})[.]yaml', path.name)
        if binding and binding[1] != sha256(raw).hexdigest():
            raise ValueError('ATTACHMENT_CONFIG_DIGEST_MISMATCH')
        data = yaml.safe_load(raw)
        keys = {'yaw_half_range_deg', 'size_growth_fraction_wdh',
                'position_half_range_tool_xy_m', 'away_from_contact_position_error_m'}
        local_axis_keys = {'longitudinal_margin_m', 'lateral_margin_m',
                           'upper_margin_m', 'lower_margin_m'}
        if isinstance(data, dict) and set(data) == {'planar_padding_m'}:
            return PlanarPaddingPolicy(**data)
        if isinstance(data, dict) and set(data) == local_axis_keys:
            return LocalAxisMarginPolicy(**data)
        if not isinstance(data, dict) or set(data) != keys:
            raise ValueError('expected planar_padding_m alone, local-axis margins '
                             '(' + ', '.join(sorted(local_axis_keys)) + '), or exactly '
                             + ', '.join(sorted(keys)))
        return EnvelopeLimits(**data)
    except (OSError, ValueError, TypeError, yaml.YAMLError) as exc:
        raise ContractViolation('ATTACHMENT_GEOMETRY_CONFIG_INVALID: %s' % exc) from exc
