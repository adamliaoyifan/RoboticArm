"""Required tool/arm checks; canonical link lists also generate the C++ lists.

Online consumers validate only. Archive migration must explicitly derive a copy
and renew its content hash, snapshot identity and provenance before submission.
"""
from copy import deepcopy

TOOL_COLLISION_LINKS = (
    "suction_panel", "eef_mount_adapter", "camera_link", "mid360_mount_frame",
)
MOVING_ARM_COLLISION_LINKS = (
    "elfin_base", "elfin_link1", "elfin_link2", "elfin_link3", "elfin_link4", "elfin_link5",
)


def _indices(acm):
    names = acm.entry_names
    defaults = acm.default_entry_names
    if (len(set(names)) != len(names) or len(acm.entry_values) != len(names)
            or any(len(row.enabled) != len(names) for row in acm.entry_values)
            or len(set(defaults)) != len(defaults)
            or len(defaults) != len(acm.default_entry_values)):
        raise ValueError("TOOL_ARM_INVALID_ACM")
    return {name: i for i, name in enumerate(names)}, dict(zip(defaults, acm.default_entry_values))


def validate_tool_arm_acm(acm):
    """Refuse explicit or default blanket permissions; never mutate the ACM.

    A default True is safe only when every required pair has an explicit False
    override. Check both matrix directions, including malformed asymmetric input.
    Wire ACM booleans cannot represent the native numerical-contact predicate.
    """
    indices, defaults = _indices(acm)
    for tool in TOOL_COLLISION_LINKS:
        for arm in MOVING_ARM_COLLISION_LINKS:
            if tool in indices and arm in indices:
                a, b = indices[tool], indices[arm]
                forbidden = acm.entry_values[a].enabled[b] or acm.entry_values[b].enabled[a]
            else:
                forbidden = defaults.get(tool, False) or defaults.get(arm, False)
            if forbidden:
                raise ValueError(f"TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:{tool}/{arm}")


def derive_corrected_scene_acm(scene_msg):
    """OFFLINE ONLY: independent copy with explicit required checks.

    This is a content transformation, not a live scene repair. Caller MUST assign
    a new identity and record old/new content hashes; unchanged labels are not
    permission to reuse cached witnesses or certificates.
    """
    from moveit_msgs.msg import AllowedCollisionEntry

    result = deepcopy(scene_msg)
    acm = result.allowed_collision_matrix
    _, defaults = _indices(acm)
    def default_allowed(first, second):
        values = [defaults[name] for name in (first, second) if name in defaults]
        return bool(values) and all(values)

    names = list(acm.entry_names)
    for name in TOOL_COLLISION_LINKS + MOVING_ARM_COLLISION_LINKS:
        if name not in names:
            names.append(name)
            for previous, row in zip(names[:-1], acm.entry_values):
                row.enabled = list(row.enabled) + [default_allowed(previous, name)]
            acm.entry_values = list(acm.entry_values) + [AllowedCollisionEntry(
                enabled=[default_allowed(name, previous) for previous in names])]
    acm.entry_names = names
    indices = {name: i for i, name in enumerate(names)}
    for tool in TOOL_COLLISION_LINKS:
        for arm in MOVING_ARM_COLLISION_LINKS:
            a, b = indices[tool], indices[arm]
            acm.entry_values[a].enabled[b] = False
            acm.entry_values[b].enabled[a] = False
    validate_tool_arm_acm(acm)
    return result
