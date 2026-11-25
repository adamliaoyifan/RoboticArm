"""Bounded autonomous workloads and descriptive stops, without capacity claims."""


def workload_count(args):
    return 3 if getattr(args, 'three_box', False) else getattr(args, 'box_count', 1)


def failure_classification(reason):
    # Only established boundary reasons are classified. Candidate exhaustion,
    # unknown failures and observation timeouts never imply a full container.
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
