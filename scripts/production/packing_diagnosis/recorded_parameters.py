"""Required replay inputs from this run, never today's installed defaults."""
import json
import math
from pathlib import Path


class DiagnosticInputError(ValueError):
    def __init__(self, reason, detail=''):
        self.reason = reason
        super().__init__(reason + (': ' + detail if detail else ''))


def collision_policy(run):
    try:
        launch = json.loads((Path(run)/'runtime/launch.json').read_text())
    except (OSError, ValueError) as error:
        raise DiagnosticInputError('RECORDED_LAUNCH_UNAVAILABLE', str(error)) from error
    if not isinstance(launch, dict) or not isinstance(launch.get('collision_policy'), dict):
        raise DiagnosticInputError('RECORDED_COLLISION_POLICY_MISSING')
    policy = launch['collision_policy']
    result = {}
    for key in ('collision_margin_m', 'vertical_collision_margin_m'):
        if key not in policy:
            raise DiagnosticInputError('RECORDED_COLLISION_POLICY_MISSING', key)
        value = policy[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise DiagnosticInputError('RECORDED_COLLISION_POLICY_INVALID', key)
        result[key] = float(value)
    return result


def archived_configuration(run, archive, *, package, parameter, default=None):
    """Map the declared package-share path into the verified source archive.

    The attachment loader's empty-path default is a named package contract.
    External/unarchived configurations cannot be recreated from their basename.
    """
    launch = json.loads((Path(run)/'runtime/launch.json').read_text())
    try:
        configured = launch['resolved'][parameter]
        if not isinstance(configured, str):
            raise ValueError('configuration path must be a string')
        if not configured and default:
            relative = Path(default)
        else:
            relative = Path(configured).relative_to(Path(launch['package_shares'][package]))
        if relative.is_absolute() or '..' in relative.parts or relative.parts[0] != 'config':
            raise ValueError('configuration is outside the declared package config directory')
        path = Path(archive)/'src'/package/relative
        if not path.is_file():
            raise ValueError('configuration bytes are absent from the run archive')
    except (KeyError, IndexError, TypeError, ValueError) as error:
        raise DiagnosticInputError('RECORDED_CONFIGURATION_UNARCHIVED', parameter+': '+str(error)) from error
    return path


def checked_release_gap(admissions, archived_gap):
    if not admissions or any(row.get('release_gap_m') != archived_gap for row in admissions):
        raise DiagnosticInputError('RECORDED_RELEASE_GAP_MISMATCH')
    return archived_gap
