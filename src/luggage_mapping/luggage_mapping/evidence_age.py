"""Shared map persistence policy; sensor freshness and lease TTL stay separate."""


def acquisition_age_admitted(age_ns, max_age_ms, *, static_environment=False,
                             declaration_only=False):
    """Never restamp data or accept future evidence.

    Static persistence is an explicit consumer premise. Epoch, validity,
    configuration, content and coverage still have to be checked by the port.
    This function grants no permission to integrate an old incoming sensor frame.
    """
    if type(static_environment) is not bool:
        raise ValueError('STATIC_ENVIRONMENT_MUST_BE_BOOL')
    return age_ns >= 0 and (static_environment or declaration_only
                            or age_ns <= max_age_ms*1_000_000)
