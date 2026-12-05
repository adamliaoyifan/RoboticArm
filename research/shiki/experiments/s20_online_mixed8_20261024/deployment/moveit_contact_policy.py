"""Translate original source support contact into a planning-only ACM rule."""
import math


def allow_source_ground_contact(request):
    if not request.get('source_id'):
        return False
    if request.get('attached') is None:
        return True
    proof=request.get('initial_support')
    if request.get('stage')!='PICK_VERTICAL_CLEARANCE' or not isinstance(proof,dict):
        return False
    depth=proof.get('measured_reference_depth_m')
    return (proof.get('native_start_validated') is True and
            isinstance(depth,(int,float)) and math.isfinite(depth) and depth>=0.)
