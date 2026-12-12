"""Installed WP-M0 boundary; scored campaigns are deliberately disabled in M0–M2."""
import argparse
import json
from pathlib import Path
from .evidence import atomic_json
from .inputs import read_matrix, matrix_receipt,baseline_tilt_diagnostic
from .judge import evaluate, certificate_facts


def parser():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--matrix',type=Path,required=True)
    p.add_argument('--phase',choices=['controls','readiness','score','audit'],required=True)
    p.add_argument('--evidence',type=Path,required=True)
    p.add_argument('--baseline-prefix',type=Path,required=True)
    p.add_argument('--candidate-prefix',type=Path,required=True)
    p.add_argument('--domain',type=int,default=224)
    p.add_argument('--cpus',type=int,nargs=2,default=[10,11])
    p.add_argument('--control-input',type=Path)
    p.add_argument('--unit',type=Path)
    p.add_argument('--cert-latency',action='store_true')
    p.add_argument('--motion-rehearsal',action='store_true')
    p.add_argument('--decision-rehearsal-unit',choices=['inputs03_seed0','inputs03_seed1','inputs03_seed2','A2_seed0','B2_seed0'])
    p.add_argument('--motion-backend', choices=('traditional', 'curobo'),
                   help='Use paired free-motion inputs for a single decision rehearsal')
    p.add_argument('--motion-source', type=Path, help='Checkout with the pinned cuRobo adapters')
    p.add_argument('--robot-config', type=Path, help='Frozen front-coarsened-1095 s20.yml')
    p.add_argument('--curobo-python', type=Path, help='Python of the dedicated CUDA worker')
    return p


def main(argv=None):
    args=parser().parse_args(argv)
    args.evidence.mkdir(parents=True,exist_ok=False)
    try:
        matrix=read_matrix(args.matrix)
        if args.domain!=224 or args.cpus!=[10,11]:
            raise ValueError('FROZEN_EXECUTION_PROFILE_MISMATCH')
        if args.baseline_prefix.resolve()!=Path('/tmp/elfin-planning-demand-v2/install-p0a-closed'):
            raise ValueError('BASELINE_PREFIX_MISMATCH')
        from .runtime_identity import verify_runtime
        atomic_json(args.evidence/'runtime_identity.json',verify_runtime(args.baseline_prefix,args.candidate_prefix))
        atomic_json(args.evidence/'input_receipt.json',matrix_receipt(matrix))
        atomic_json(args.evidence/'baseline_tilt_diagnostic.json',baseline_tilt_diagnostic(matrix))
        if args.phase=='score':
            raise ValueError('SCORING_NOT_AUTHORIZED_WP_M0_M2')
        from .motion_profile import paired_profile
        profile = paired_profile(args)
        if args.phase=='controls':
            if args.control_input is None:
                raise ValueError('CONTROL_INPUT_REQUIRED')
            result=evaluate(json.loads(args.control_input.read_text()))
            result['scope']='judge policy control; synthetic facts are not product observations'
        elif args.phase=='readiness' and args.cert_latency:
            from .cert_latency import measure
            timing=measure(matrix,args.evidence/'certification_latency',args.baseline_prefix)
            result=dict(verdict='PASS' if timing['fits_10s'] else 'BLOCKED',
                        reasons=[] if timing['fits_10s'] else ['CERTIFICATION_RESERVE_EXCEEDS_DEADLINE'],
                        certification_reserve_s=timing['reserve_s'],scoring=False)
        elif args.phase=='readiness' and args.decision_rehearsal_unit:
            from .decision_rehearsal import run
            result=run(matrix,args.decision_rehearsal_unit,args.evidence/'decision',args.baseline_prefix,args.candidate_prefix,
                replay_tools=args.matrix.resolve().parents[2]/'scripts/production', profile=profile,
                restore_tools=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211'))
        elif args.phase=='readiness' and args.motion_rehearsal:
            from .motion_rehearsal import run
            result=run(matrix,args.evidence/'motion',args.baseline_prefix,args.candidate_prefix)
        elif args.phase=='audit':
            if args.unit is None:
                raise ValueError('AUDIT_UNIT_REQUIRED')
            from .unit_audit import audit_unit
            result=audit_unit(args.unit,args.evidence,args.candidate_prefix,args.baseline_prefix)
        else:
            raise ValueError('READINESS_MODE_REQUIRED')
        atomic_json(args.evidence/'result.json',result)
        print(json.dumps(result))
        return 0 if result['verdict']=='PASS' else 1
    except (ValueError,KeyError,FileNotFoundError,RuntimeError,TimeoutError) as error:
        result=dict(verdict='BLOCKED',reasons=[str(error)],scoring=False)
        atomic_json(args.evidence/'result.json',result)
        print(json.dumps(result))
        return 2
