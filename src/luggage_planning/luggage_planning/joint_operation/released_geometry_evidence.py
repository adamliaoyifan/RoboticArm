"""Post-release evidence, with no collision-world or map mutation capability.

Fresh negative observations are necessary but not sufficient to replace the
attachment-derived static bound. Sensor/TF spatial error qualification remains
separate; this recorder must never promote a temporal proof to that authority.
"""
from dataclasses import asdict
import json


def record_released_geometry_evidence(baseline, observed, settled_stamp_ns, *,
                                      qualify_transitions, record, qualify_geometry=None):
    result = (qualify_transitions(baseline, observed, settled_stamp_ns)
              if qualify_transitions is not None else None)
    geometry = qualify_geometry(observed, result) if qualify_geometry is not None else None
    qualified = geometry is not None and geometry.qualified
    basis=getattr(geometry,'spatial_basis','none') if geometry is not None else 'none'
    evidence = dict(
        schema='released_geometry_evidence_v1',
        baseline_source=asdict(baseline.source),
        observed_source=asdict(observed.source),
        settled_stamp_ns=settled_stamp_ns,
        temporal_evidence=(result.record() if result is not None else dict(
            qualified=False, reason='BACKEND_HAS_NO_RECEIPT_WINDOW')),
        static_geometry_qualified=qualified and basis=='calibrated',
        static_geometry_admitted_under_policy=qualified,
        spatial_basis=basis,
        sensor_calibration_verified=qualified and basis=='calibrated',
        static_geometry_action=('publish_assumption_conditioned_settled_bound' if basis=='engineering_assumption'
            else 'publish_qualified_settled_bound') if qualified else 'retain_existing_bound',
        missing_qualification='' if qualified else (geometry.reason if geometry is not None else 'NEGATIVE_OBSERVATION_SPATIAL_ERROR_BOUND'),
    )
    record('released_geometry_evidence.json', json.dumps(evidence, sort_keys=True).encode())
    return evidence
