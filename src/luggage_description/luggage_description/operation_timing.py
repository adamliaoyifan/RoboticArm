"""Operation timing shared by the planning host and the perception owner."""
import math


ATTACHMENT_MAX_AGE_NS = 60_000_000_000


def validate_preparation_budget(seconds):
    if isinstance(seconds, bool) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('FINITE_POSITIVE_PREPARATION_WATCHDOG_REQUIRED')


def execution_observation_age_limit_ns(max_preparation_budget_s):
    """Bound a new action from the original acquisition, including preparation."""
    validate_preparation_budget(max_preparation_budget_s)
    return ATTACHMENT_MAX_AGE_NS + math.ceil(max_preparation_budget_s * 1e9)


def operation_evidence_lifetime_s(config):
    """Keep the original binding through execution without renewing its timestamp."""
    preparation = float(config['operation_prepare_budget_s'])
    execution = float(config.get('operation_execution_budget_s', 600.))
    if not math.isfinite(execution) or execution <= 0:
        raise ValueError('FINITE_OPERATION_EXECUTION_BUDGET_REQUIRED')
    return execution_observation_age_limit_ns(preparation) / 1e9 + execution
