"""Generate native constants from the dependency-free Python policy source."""
import json
from pathlib import Path
import runpy
import sys

policy = runpy.run_path(sys.argv[1])
lines = ['// Generated from tool_arm_acm_policy.py; do not edit.', '#pragma once',
         '#include <array>', 'namespace luggage_planning {']
for source, target in [('TOOL_COLLISION_LINKS', 'kToolCollisionLinks'),
                       ('MOVING_ARM_COLLISION_LINKS', 'kMovingArmCollisionLinks')]:
    values = policy[source]
    assert len(set(values)) == len(values)
    lines.append('inline constexpr std::array<const char*, %d> %s = {%s};' % (
        len(values), target, ', '.join(json.dumps(v) for v in values)))
lines.append('}')
Path(sys.argv[2]).write_text('\n'.join(lines) + '\n')
