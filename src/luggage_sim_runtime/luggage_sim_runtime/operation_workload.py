"""Autonomous arrivals and descriptive stops, without capacity claims."""
from pathlib import Path


def require_capacity_resource_headroom(run_dir, record):
    """Consume the passive collector's stop only before spawning the next box."""
    boundary_stop=Path(run_dir).parent/'metrics/boundary_stop.json'
    if boundary_stop.is_file():
        record('capacity_resource_stop.json',boundary_stop.read_bytes())
        raise RuntimeError('CAPACITY_RESOURCE_LIMIT')


def workload_count(args) -> int | None:
    """None requests arrivals until refusal or cancellation."""
    return 3 if getattr(args, 'three_box', False) else getattr(args, 'box_count', 1)


def failure_classification(reason):
    # Only established boundary reasons are classified. Candidate exhaustion,
    # unknown failures and observation timeouts never imply a full container.
    if 'CAPACITY_RESOURCE_LIMIT' in reason:
        return 'resource_limit'
    if any(code in reason for code in ('EVIDENCE_BUDGET','EVIDENCE_CAP','WINDOW_DROPPED','CAPTURE_')):
        return 'diagnostic_capture_exhausted'
    if any(code in reason for code in ('OBSERVATION_TIMEOUT','OBSERVATION_UNAVAILABLE','INSUFFICIENT_OBSERVATION',
                                      'ENTRY_SURVEY_INCOMPLETE','ENTRY_SURVEY_NO_OBSERVED_CELLS')):
        return 'observation_insufficient'
    if 'SEARCH_INCOMPLETE' in reason:
        return 'search_incomplete'
    if 'EXECUTE:' in reason:
        return 'execution_failed'
    return 'unclassified_failure'
