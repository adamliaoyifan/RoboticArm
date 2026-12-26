"""Independent analytical truth for centred, symmetric controlled plates only.

This module never constructs a placement request. The prescribed layout,
fault index and acceptance labels are fixed before observing any output.
"""

import math


# Number of guaranteed squares and required witness on failure.
CASES = {
    'flat': ('proved', 100, None),
    'area60': ('proved', 60, None),
    'area59': ('rejected', 59, 'insufficient_support'),
    'repeat_only': ('missing', 0, 'unknown_height'),
    'bump': ('rejected', 99, 'interference'),
    'hole': ('proved', 99, None),
    'conflict': ('missing', 99, 'height_conflict'),
    'pair_equal': ('proved', 60, None),
    'pair_height': ('rejected', 30, 'suspended:right'),
    'pair_capacity': ('rejected', 60, 'capacity:right'),
    'pair_pressure': ('rejected', 60, 'pressure:left'),
    'pair_tipping': ('rejected', 60, 'tipping:right'),
    'pair_span': ('rejected', 60, 'span'),
    'pair_com': ('rejected', 60, 'com_boundary'),
}


def reference(case):
    verdict, squares, reason = CASES[case]
    expected = dict(verdict=verdict, support_ratio=squares/100, reason=reason)
    if case in ('flat', 'area60', 'pair_equal'):
        # Reflection symmetry and zero applied moment imply equal deflection
        # everywhere, independent of the implementation's stiffness matrix.
        area = .550 * .400 * squares/100
        force = 9.81 * .055 * (119.7 + 468.5*.055)
        sides = ('left', 'right') if case == 'pair_equal' else ('single',)
        expected.update(reactions_n={s: force/len(sides) for s in sides},
                        peak_pressure_pa=force/area, settlement_m=force/area/2.e6)
    return expected


def compare(expected, result):
    if result['verdict'] != expected['verdict']:
        return 'verdict'
    if expected['reason'] and expected['reason'] not in result['reasons']:
        return 'reason'
    if not math.isclose(expected['support_ratio'], result['support_ratio'], abs_tol=1e-12):
        return 'support_ratio'
    for side, force in expected.get('reactions_n', {}).items():
        observed = result['scenarios'][0]
        for metric, values, target in (
                ('reaction', observed['reactions_n'][side], force),
                ('pressure', [observed['peak_pressure_pa'][side]], expected['peak_pressure_pa']),
                ('settlement', observed['settlement_m'][side], expected['settlement_m'])):
            if not all(math.isclose(v, target, rel_tol=1e-10) for v in values):
                return metric
    return None
